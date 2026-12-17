/*
Copyright (c) 2010-2016, Mathieu Labbe - IntRoLab - Universite de Sherbrooke
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:
    * Redistributions of source code must retain the above copyright
      notice, this list of conditions and the following disclaimer.
    * Redistributions in binary form must reproduce the above copyright
      notice, this list of conditions and the following disclaimer in the
      documentation and/or other materials provided with the distribution.
    * Neither the name of the Universite de Sherbrooke nor the
      names of its contributors may be used to endorse or promote products
      derived from this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY
DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
(INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
(INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*/

#include <rtabmap_sync/stereo_sync.hpp>

#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/image_encodings.hpp>

#ifdef PRE_ROS_IRON
#include <cv_bridge/cv_bridge.h>
#else
#include <cv_bridge/cv_bridge.hpp>
#endif
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <regex>
#include <sstream>
#include <string>
#include <vector>

#include "rtabmap/core/Compression.h"
#include "rtabmap/utilite/UConversion.h"
#include "rtabmap_conversions/MsgConversion.h"

namespace rtabmap_sync
{

namespace
{

// 读取 persist 的 delta_R yaml（固定格式 delta_R_rvec: [x, y, z]），
// 不引入 yaml-cpp 依赖，用轻量解析，只信任自标定节点生成的文件。
bool parseDeltaRFile(const std::string & path, cv::Vec3d & omega, std::string & err)
{
	std::ifstream in(path);
	if(!in.is_open())
	{
		err = "file not found or unreadable";
		return false;
	}
	std::stringstream ss;
	ss << in.rdbuf();
	std::string content = ss.str();

	size_t key = content.find("delta_R_rvec");
	if(key == std::string::npos)
	{
		err = "missing field delta_R_rvec";
		return false;
	}
	size_t lb = content.find('[', key);
	size_t rb = content.find(']', lb);
	if(lb == std::string::npos || rb == std::string::npos || rb <= lb)
	{
		err = "malformed delta_R_rvec list";
		return false;
	}
	std::string inside = content.substr(lb + 1, rb - lb - 1);

	std::regex numRe(R"([-+]?[0-9]*\.?[0-9]+([eE][-+]?[0-9]+)?)");
	std::vector<double> nums;
	auto begin = std::sregex_iterator(inside.begin(), inside.end(), numRe);
	auto end = std::sregex_iterator();
	for(auto it = begin; it != end; ++it)
	{
		nums.push_back(std::stod(it->str()));
	}
	if(nums.size() < 3)
	{
		err = "delta_R_rvec must contain 3 numbers";
		return false;
	}
	omega = cv::Vec3d(nums[0], nums[1], nums[2]);
	return true;
}

std::string expandHome(const std::string & path)
{
	if(path.size() >= 2 && path[0] == '~')
	{
		const char * home = std::getenv("HOME");
		if(home)
		{
			return std::string(home) + path.substr(1);
		}
	}
	return path;
}

} // namespace

StereoSync::StereoSync(const rclcpp::NodeOptions & options) :
		Node("stereo_sync", options),
		compressedRate_(0),
		approxSyncMaxInterval_(0.0),
		approxSync_(0),
		exactSync_(0),
		rectifyScale_(0.5),
		deltaRLoaded_(false),
		rectifyMapsReady_(false),
		deltaRVec_(0, 0, 0)
{
	int topicQueueSize = 10;
	int syncQueueSize = 10;
	bool approxSync = false;
	int qos = RMW_QOS_POLICY_RELIABILITY_SYSTEM_DEFAULT;
	approxSync = this->declare_parameter("approx_sync", approxSync);
	approxSyncMaxInterval_ = this->declare_parameter("approx_sync_max_interval", approxSyncMaxInterval_);
	topicQueueSize = this->declare_parameter("topic_queue_size", topicQueueSize);
	int queueSize = this->declare_parameter("queue_size", -1);
	if(queueSize != -1)
	{
		syncQueueSize = queueSize;
		RCLCPP_WARN(this->get_logger(), "Parameter \"queue_size\" has been renamed "
				 "to \"sync_queue_size\" and will be removed "
				 "in future versions! The value (%d) is copied to "
				 "\"sync_queue_size\".", syncQueueSize);
	}
	syncQueueSize = this->declare_parameter("sync_queue_size", syncQueueSize);
	qos = this->declare_parameter("qos", qos);
	int qosCamInfo = this->declare_parameter("qos_camera_info", qos);
	compressedRate_ = this->declare_parameter("compressed_rate", compressedRate_);
	std::string imageTransport = this->declare_parameter("image_transport", std::string("raw"));
	rectifyScale_ = this->declare_parameter("rectify_scale", rectifyScale_);
	if(rectifyScale_ <= 0.0 || rectifyScale_ > 1.0)
	{
		RCLCPP_WARN(this->get_logger(), "rectify_scale=%.3f 越界(应 0<scale<=1)，钳制为 0.5。", rectifyScale_);
		rectifyScale_ = 0.5;
	}

	RCLCPP_INFO(this->get_logger(), "%s: approx_sync = %s", get_name(), approxSync?"true":"false");
	RCLCPP_INFO(this->get_logger(), "%s: approx_sync_max_interval = %f", get_name(), approxSyncMaxInterval_);
	RCLCPP_INFO(this->get_logger(), "%s: topic_queue_size  = %d", get_name(), topicQueueSize);
	RCLCPP_INFO(this->get_logger(), "%s: sync_queue_size   = %d", get_name(), syncQueueSize);
	RCLCPP_INFO(this->get_logger(), "%s: qos             = %d", get_name(), qos);
	RCLCPP_INFO(this->get_logger(), "%s: qos_camera_info = %d", get_name(), qosCamInfo);
	RCLCPP_INFO(this->get_logger(), "%s: compressed_rate = %f", get_name(), compressedRate_);
	RCLCPP_INFO(this->get_logger(), "%s: image_transport = %s", get_name(), imageTransport.c_str());

	rgbdImagePub_ = create_publisher<rtabmap_msgs::msg::RGBDImage>("rgbd_image", rclcpp::QoS(1).reliability((rmw_qos_reliability_policy_t)qos));
	rgbdImageCompressedPub_ = create_publisher<rtabmap_msgs::msg::RGBDImage>("rgbd_image/compressed", rclcpp::QoS(1).reliability((rmw_qos_reliability_policy_t)qos));

	if(approxSync)
	{
		approxSync_ = new message_filters::Synchronizer<MyApproxSyncPolicy>(MyApproxSyncPolicy(syncQueueSize), imageLeftSub_, imageRightSub_);
		if(approxSyncMaxInterval_>0.0)
			approxSync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(approxSyncMaxInterval_));
		approxSync_->registerCallback(std::bind(&StereoSync::callback, this, std::placeholders::_1, std::placeholders::_2));
	}
	else
	{
		exactSync_ = new message_filters::Synchronizer<MyExactSyncPolicy>(MyExactSyncPolicy(syncQueueSize), imageLeftSub_, imageRightSub_);
		exactSync_->registerCallback(std::bind(&StereoSync::callback, this, std::placeholders::_1, std::placeholders::_2));
	}

	std::string leftTopic = this->get_node_topics_interface()->resolve_topic_name("left/image_rect"); // Humble/Jazzy don't resolve base topic, fixed by https://github.com/ros-perception/image_common/commit/ea7589ae8c1f7ecb83d6aab7b4c890c2d630d27a
	std::string rightTopic = this->get_node_topics_interface()->resolve_topic_name("right/image_rect"); // Humble/Jazzy don't resolve base topic, fixed by https://github.com/ros-perception/image_common/commit/ea7589ae8c1f7ecb83d6aab7b4c890c2d630d27a
#ifdef PRE_ROS_LYRICAL
	image_transport::TransportHints hints(this); // using "image_transport" parameter
	imageLeftSub_.subscribe(this, leftTopic, hints.getTransport(), rclcpp::QoS(topicQueueSize).reliability((rmw_qos_reliability_policy_t)qos).get_rmw_qos_profile());
	imageRightSub_.subscribe(this, rightTopic, hints.getTransport(), rclcpp::QoS(topicQueueSize).reliability((rmw_qos_reliability_policy_t)qos).get_rmw_qos_profile());
#else
	image_transport::TransportHints hints(*this); // using "image_transport" parameter
	imageLeftSub_.subscribe(*this, leftTopic, hints.getTransport(), rclcpp::QoS(topicQueueSize).reliability((rmw_qos_reliability_policy_t)qos));
	imageRightSub_.subscribe(*this, rightTopic, hints.getTransport(), rclcpp::QoS(topicQueueSize).reliability((rmw_qos_reliability_policy_t)qos));
#endif
	cameraInfoLeftSub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
		"left/camera_info",
		rclcpp::QoS(topicQueueSize).reliability((rmw_qos_reliability_policy_t)qosCamInfo).transient_local(),
		std::bind(&StereoSync::cameraInfoLeftCallback, this, std::placeholders::_1));
	cameraInfoRightSub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
		"right/camera_info",
		rclcpp::QoS(topicQueueSize).reliability((rmw_qos_reliability_policy_t)qosCamInfo).transient_local(),
		std::bind(&StereoSync::cameraInfoRightCallback, this, std::placeholders::_1));

std::string subscribedTopicsMsg = uFormat("\n%s subscribed to (%s sync%s):\n   %s,\n   %s,\n   %s [cached],\n   %s [cached]",
					get_name(),
					approxSync?"approx":"exact",
					approxSync&&approxSyncMaxInterval_!=0.0?uFormat(", max interval=%fs", approxSyncMaxInterval_).c_str():"",
					imageLeftSub_.getSubscriber().getTopic().c_str(),
					imageRightSub_.getSubscriber().getTopic().c_str(),
					cameraInfoLeftSub_->get_topic_name(),
					cameraInfoRightSub_->get_topic_name());

	RCLCPP_INFO(this->get_logger(), "%s", subscribedTopicsMsg.c_str());

	syncDiagnostic_.reset(new SyncDiagnostic(this));
	syncDiagnostic_->init(imageLeftSub_.getSubscriber().getTopic(),
		uFormat("%s: Did not receive data since 5 seconds! Make sure the input topics are "
				"published (\"$ rostopic hz my_topic\") and the timestamps in their "
				"header are set. Ajusting topic_queue_size (%d) and sync_queue_size (%d) "
				"can also help for better synchronization if framerates and/or delays are different.%s%s",
				get_name(),
				topicQueueSize,
				syncQueueSize,
				approxSync?"":"Parameter \"approx_sync\" is false, which means that input "
					"topics should have all the exact timestamp for the callback to be called.",
				subscribedTopicsMsg.c_str()));

	loadDeltaRConfig();
}

StereoSync::~StereoSync()
{
	delete approxSync_;
	delete exactSync_;
}

void StereoSync::loadDeltaRConfig()
{
	deltaRFile_ = this->declare_parameter("delta_R_file", std::string(""));
	if(deltaRFile_.empty())
	{
		RCLCPP_INFO(this->get_logger(), "delta_R_file 未设置，直通（不做 δR 二次 rectify）。");
		return;
	}
	std::string path = expandHome(deltaRFile_);
	std::string err;
	if(!parseDeltaRFile(path, deltaRVec_, err))
	{
		RCLCPP_WARN(this->get_logger(), "delta_R_file '%s' 无法加载(%s)，直通不校正。"
				"请先运行自标定节点(stereo_self_calib.py)生成 delta R。", path.c_str(), err.c_str());
		return;
	}
	deltaRLoaded_ = true;
	cv::Mat rvec(3, 1, CV_64FC1);
	rvec.at<double>(0) = deltaRVec_[0];
	rvec.at<double>(1) = deltaRVec_[1];
	rvec.at<double>(2) = deltaRVec_[2];
	cv::Rodrigues(rvec, RDelta_);
	cv::Rodrigues(rvec * 0.5, RDeltaHalf_);
	cv::Rodrigues(rvec * -0.5, RDeltaMinusHalf_);
	RCLCPP_INFO(this->get_logger(), "delta_R_file 已加载: delta_R_rvec=[%.6f, %.6f, %.6f] rad (%.4f deg)",
			deltaRVec_[0], deltaRVec_[1], deltaRVec_[2],
			cv::norm(rvec) * 180.0 / CV_PI);
}

void StereoSync::tryPrepareRectification()
{
	if(rectifyMapsReady_ || !deltaRLoaded_)
	{
		return;
	}
	sensor_msgs::msg::CameraInfo::ConstSharedPtr camL, camR;
	{
		std::lock_guard<std::mutex> lock(cameraInfoMutex_);
		camL = cameraInfoLeft_;
		camR = cameraInfoRight_;
	}
	if(!camL || !camR)
	{
		return;
	}

	// K_p = rectify 后 P 矩阵的 3x3 部分（左右一致，fx=452），用于二次 rectify 单应。
	cv::Mat P(3, 4, CV_64FC1);
	memcpy(P.data, camL->p.data(), 12 * sizeof(double));
	cv::Mat Kp = P.colRange(0, 3).clone();
	cv::Mat KpInv = Kp.inv();
	homographyL_ = Kp * RDeltaHalf_ * KpInv;
	homographyR_ = Kp * RDeltaMinusHalf_ * KpInv;

	// 预计算 remap 映射（H 固定 → 映射表定值，逐帧 remap 最快）。
	// H 作用在全分辨率像素坐标；映射/输出尺寸 = 原始尺寸 × rectify_scale。
	// 对输出像素 (u,v)（降采样坐标）换算回全分辨率 (u/s, v/s) 再套 H⁻¹ 求源坐标，
	// 因此输入仍喂全分辨率左/右图，remap 一步输出小图，垂直视差修正不损失精度。
	const double s = rectifyScale_;
	const int outW = (int)std::lround((double)camL->width * s);
	const int outH = (int)std::lround((double)camL->height * s);
	auto buildMap = [&](const cv::Mat & H, int w, int h, cv::Mat & mapX, cv::Mat & mapY) {
		cv::Mat Hinv = H.inv();
		mapX.create(h, w, CV_32FC1);
		mapY.create(h, w, CV_32FC1);
		for(int v = 0; v < h; ++v)
		{
			float * xr = mapX.ptr<float>(v);
			float * yr = mapY.ptr<float>(v);
			double vv = (double)v / s;
			for(int u = 0; u < w; ++u)
			{
				double uu = (double)u / s;
				double den = Hinv.at<double>(2, 0) * uu + Hinv.at<double>(2, 1) * vv + Hinv.at<double>(2, 2);
				if(std::fabs(den) < 1e-12)
				{
					den = 1e-12;
				}
				xr[u] = (float)((Hinv.at<double>(0, 0) * uu + Hinv.at<double>(0, 1) * vv + Hinv.at<double>(0, 2)) / den);
				yr[u] = (float)((Hinv.at<double>(1, 0) * uu + Hinv.at<double>(1, 1) * vv + Hinv.at<double>(1, 2)) / den);
			}
		}
	};
	buildMap(homographyL_, std::max(1, outW), std::max(1, outH), mapXL_, mapYL_);
	buildMap(homographyR_, std::max(1, outW), std::max(1, outH), mapXR_, mapYR_);

	// camera_info R 更新：R_new = R_delta @ R_o
	auto roFromCamInfo = [](const sensor_msgs::msg::CameraInfo::ConstSharedPtr & c) {
		cv::Mat R = cv::Mat::eye(3, 3, CV_64FC1);
		if(c->r.size() == 9)
		{
			memcpy(R.data, c->r.data(), 9 * sizeof(double));
		}
		return R;
	};
	rectRLeft_ = RDelta_ * roFromCamInfo(camL);
	rectRRight_ = RDelta_ * roFromCamInfo(camR);

	rectifyMapsReady_ = true;
	RCLCPP_INFO(this->get_logger(), "δR 二次 rectify 已激活：逐帧 remap 左右图并更新 camera_info R（rectify_scale=%.3f，输出 %dx%d）。",
			s, std::max(1, outW), std::max(1, outH));
}

void StereoSync::cameraInfoLeftCallback(const sensor_msgs::msg::CameraInfo::ConstSharedPtr cameraInfoLeft)
{
	{
		std::lock_guard<std::mutex> lock(cameraInfoMutex_);
		cameraInfoLeft_ = cameraInfoLeft;
	}
	tryPrepareRectification();
}

void StereoSync::cameraInfoRightCallback(const sensor_msgs::msg::CameraInfo::ConstSharedPtr cameraInfoRight)
{
	{
		std::lock_guard<std::mutex> lock(cameraInfoMutex_);
		cameraInfoRight_ = cameraInfoRight;
	}
	tryPrepareRectification();
}

void StereoSync::callback(
		const sensor_msgs::msg::Image::ConstSharedPtr imageLeft,
		const sensor_msgs::msg::Image::ConstSharedPtr imageRight)
{
	syncDiagnostic_->tickInput(imageLeft->header.stamp);

	sensor_msgs::msg::CameraInfo::ConstSharedPtr cameraInfoLeft;
	sensor_msgs::msg::CameraInfo::ConstSharedPtr cameraInfoRight;
	{
		std::lock_guard<std::mutex> lock(cameraInfoMutex_);
		cameraInfoLeft = cameraInfoLeft_;
		cameraInfoRight = cameraInfoRight_;
	}
	// camera_info 是 latch 静态标定，尚未收到第一份时跳过这帧，不阻塞左右图同步流。
	if(!cameraInfoLeft || !cameraInfoRight)
	{
		return;
	}

	if(rgbdImagePub_->get_subscription_count() || rgbdImageCompressedPub_->get_subscription_count())
	{
		double leftStamp = rtabmap_conversions::timestampFromROS(imageLeft->header.stamp);
		double rightStamp = rtabmap_conversions::timestampFromROS(imageRight->header.stamp);

		double stampDiff = fabs(leftStamp - rightStamp);
		if(stampDiff > 0.010)
		{
			RCLCPP_WARN(this->get_logger(), "The time difference between left and right frames is "
					"high (diff=%fs, left=%fs, right=%fs). If your left and right cameras are hardware "
					"synchronized, use approx_sync:=false. Otherwise, you may want "
					"to set approx_sync_max_interval lower than 0.01s to reject spurious bad synchronizations.",
					stampDiff,
					leftStamp,
					rightStamp);
		}

		rtabmap_msgs::msg::RGBDImage::UniquePtr msg(new rtabmap_msgs::msg::RGBDImage);
		msg->header.frame_id = cameraInfoLeft->header.frame_id;
		// Use the image exposure stamp, not now(): rtabmap's mapping node pairs
		// this RGBDImage with the lidar scan (/cloud_registered_body_zup) on the
		// OUTER header.stamp. A now() stamp (= exposure + full pipeline queueing
		// latency) would pair every image with a several-hundred-ms-later scan,
		// attaching words3 to the wrong pose (wrong loop closures / ghosting).
		msg->header.stamp = leftStamp > rightStamp ? imageLeft->header.stamp : imageRight->header.stamp;
		msg->rgb_camera_info = *cameraInfoLeft;
		msg->depth_camera_info = *cameraInfoRight;

		// δR 二次 rectify：更新 camera_info R（R_new = R_delta @ R_o），并对左右图做二次 remap。
		bool remapped = false;
		cv::Mat leftRect, rightRect;
		if(rectifyMapsReady_)
		{
			memcpy(msg->rgb_camera_info.r.data(), rectRLeft_.data, 9 * sizeof(double));
			memcpy(msg->depth_camera_info.r.data(), rectRRight_.data, 9 * sizeof(double));

			// 输出分辨率已按 rectify_scale 缩放（= remap 映射尺寸），需同步缩放
			// camera_info 的 width/height 与内参 K/P（fx/fy/cx/cy 及 P(0,3) baseline 项），
			// 否则下游 CameraModel 的 imageSize 与实际图不符会断言失败。
			const double s = rectifyScale_;
			const int outW = mapXL_.cols;
			const int outH = mapXL_.rows;
			msg->rgb_camera_info.width = (uint32_t)outW;
			msg->rgb_camera_info.height = (uint32_t)outH;
			msg->depth_camera_info.width = (uint32_t)outW;
			msg->depth_camera_info.height = (uint32_t)outH;
			if(msg->rgb_camera_info.k.size() == 9)
			{
				msg->rgb_camera_info.k[0] *= s; msg->rgb_camera_info.k[2] *= s;
				msg->rgb_camera_info.k[4] *= s; msg->rgb_camera_info.k[5] *= s;
			}
			if(msg->rgb_camera_info.p.size() == 12)
			{
				msg->rgb_camera_info.p[0] *= s; msg->rgb_camera_info.p[2] *= s; msg->rgb_camera_info.p[3] *= s;
				msg->rgb_camera_info.p[5] *= s; msg->rgb_camera_info.p[6] *= s;
			}
			if(msg->depth_camera_info.k.size() == 9)
			{
				msg->depth_camera_info.k[0] *= s; msg->depth_camera_info.k[2] *= s;
				msg->depth_camera_info.k[4] *= s; msg->depth_camera_info.k[5] *= s;
			}
			if(msg->depth_camera_info.p.size() == 12)
			{
				msg->depth_camera_info.p[0] *= s; msg->depth_camera_info.p[2] *= s; msg->depth_camera_info.p[3] *= s;
				msg->depth_camera_info.p[5] *= s; msg->depth_camera_info.p[6] *= s;
			}

			cv_bridge::CvImageConstPtr leftPtr;
			cv_bridge::CvImageConstPtr rightPtr;
			try {
				leftPtr = cv_bridge::toCvShare(imageLeft);
				rightPtr = cv_bridge::toCvShare(imageRight);
			}
			catch(cv::Exception& e) {
				UFATAL("Fatal error while converting image (do you have multiple opencv versions? if so, make sure cv_bridge is loading the right opencv libraries on runtime): %s", e.what());
			}
			cv::remap(leftPtr->image, leftRect, mapXL_, mapYL_, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0));
			cv::remap(rightPtr->image, rightRect, mapXR_, mapYR_, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0));
			remapped = true;
		}

		if(rgbdImageCompressedPub_->get_subscription_count())
		{
			bool publishCompressed = true;
			if (compressedRate_ > 0.0)
			{
				if ( lastCompressedPublished_ + rclcpp::Duration::from_seconds(1.0/compressedRate_) > now())
				{
					RCLCPP_DEBUG(this->get_logger(), "throttle last update at %f skipping", lastCompressedPublished_.seconds());
					publishCompressed = false;
				}
			}

			if(publishCompressed)
			{
				lastCompressedPublished_ = now();

				rtabmap_msgs::msg::RGBDImage::UniquePtr msgCompressed(new rtabmap_msgs::msg::RGBDImage);
				*msgCompressed = *msg;

				if(remapped)
				{
					cv_bridge::CvImage outLeft(imageLeft->header, imageLeft->encoding, leftRect);
					outLeft.toCompressedImageMsg(msgCompressed->rgb_compressed, cv_bridge::JPG);
					cv_bridge::CvImage outRight(imageRight->header, imageRight->encoding, rightRect);
					outRight.toCompressedImageMsg(msgCompressed->depth_compressed, cv_bridge::JPG);
				}
				else
				{
					cv_bridge::CvImageConstPtr imagePtr;
					try {
						imagePtr = cv_bridge::toCvShare(imageLeft);
					}
					catch(cv::Exception& e) {
						UFATAL("Fatal error while converting left image (do you have multiple opencv versions? if so, make sure cv_bridge is loading the right opencv libraries on runtime): %s", e.what());
					}
					imagePtr->toCompressedImageMsg(msgCompressed->rgb_compressed, cv_bridge::JPG);

					cv_bridge::CvImageConstPtr imageDepthPtr;
					try {
						imageDepthPtr = cv_bridge::toCvShare(imageRight);
					}
					catch(cv::Exception& e) {
						UFATAL("Fatal error while converting right image (do you have multiple opencv versions? if so, make sure cv_bridge is loading the right opencv libraries on runtime): %s", e.what());
					}
					imageDepthPtr->toCompressedImageMsg(msgCompressed->depth_compressed, cv_bridge::JPG);
				}

				rgbdImageCompressedPub_->publish(std::move(msgCompressed));
			}
		}

		if(rgbdImagePub_->get_subscription_count())
		{
			if(remapped)
			{
				cv_bridge::CvImage outLeft(imageLeft->header, imageLeft->encoding, leftRect);
				cv_bridge::CvImage outRight(imageRight->header, imageRight->encoding, rightRect);
				outLeft.toImageMsg(msg->rgb);
				outRight.toImageMsg(msg->depth);
			}
			else
			{
				msg->rgb = *imageLeft;
				msg->depth = *imageRight;
			}
			rgbdImagePub_->publish(std::move(msg));
		}

		if( leftStamp != rtabmap_conversions::timestampFromROS(imageLeft->header.stamp) ||
			rightStamp != rtabmap_conversions::timestampFromROS(imageRight->header.stamp))
		{
			RCLCPP_ERROR(this->get_logger(), "Input stamps changed between the beginning and the end of the callback! Make "
					"sure the node publishing the topics doesn't override the same data after publishing them. A "
					"solution is to use this node within another nodelet manager. Stamps: "
					"left%f->%f right=%f->%f",
					leftStamp, rtabmap_conversions::timestampFromROS(imageLeft->header.stamp),
					rightStamp, rtabmap_conversions::timestampFromROS(imageRight->header.stamp));
		}
	}
	syncDiagnostic_->tickOutput(imageLeft->header.stamp);
}

}

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rtabmap_sync::StereoSync)

