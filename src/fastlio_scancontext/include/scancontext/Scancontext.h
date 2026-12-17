#pragma once

#include <ctime>
#include <cassert>
#include <cmath>
#include <utility>
#include <vector>
#include <algorithm>
#include <cstdlib>
#include <memory>
#include <iostream>

#include <Eigen/Dense>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>

#include "nanoflann.hpp"
#include "KDTreeVectorOfVectorsAdaptor.h"

#include "tictoc.h"

using namespace Eigen;
using namespace nanoflann;

using std::cout;
using std::endl;
using std::make_pair;

using std::atan2;
using std::cos;
using std::sin;

// Ported from gisbi-kim/scancontext (IROS 2018). OpenCV / cv_bridge includes
// were dropped: the descriptor core only uses Eigen + PCL. Parameters are
// non-const members so the ROS node can override them for the E1R (indoor,
// ~20 m range) deployment.
using SCPointType = pcl::PointXYZI; // using xyz only. max-height encoding by default.
using KeyMat = std::vector<std::vector<float> >;
using InvKeyTree = KDTreeVectorOfVectorsAdaptor< KeyMat, float >;

float xy2theta( const float & _x, const float & _y );
MatrixXd circshift( MatrixXd &_mat, int _num_shift );
std::vector<float> eig2stdvec( MatrixXd _eigmat );

class SCManager
{
public:
    SCManager( ) = default;

    Eigen::MatrixXd makeScancontext( pcl::PointCloud<SCPointType> & _scan_down );
    Eigen::MatrixXd makeRingkeyFromScancontext( Eigen::MatrixXd &_desc );
    Eigen::MatrixXd makeSectorkeyFromScancontext( Eigen::MatrixXd &_desc );

    int fastAlignUsingVkey ( MatrixXd & _vkey1, MatrixXd & _vkey2 );
    double distDirectSC ( MatrixXd &_sc1, MatrixXd &_sc2 );
    std::pair<double, int> distanceBtnScanContext ( MatrixXd &_sc1, MatrixXd &_sc2 );

    // User-side API
    void makeAndSaveScancontextAndKeys( pcl::PointCloud<SCPointType> & _scan_down );
    std::pair<int, float> detectLoopClosureID( void ); // int: nearest node index, float: relative yaw

public:
    // hyper parameters (configurable; defaults tuned for indoor E1R, ~20 m range)
    double LIDAR_HEIGHT = 0.0; // 0 when scans are already in the body frame.

    int    PC_NUM_RING = 20;
    int    PC_NUM_SECTOR = 60;
    double PC_MAX_RADIUS = 25.0;   // E1R indoor range; original paper used 80 m.
    double PC_UNIT_SECTORANGLE = 360.0 / double(PC_NUM_SECTOR);
    double PC_UNIT_RINGGAP = PC_MAX_RADIUS / double(PC_NUM_RING);

    int    NUM_EXCLUDE_RECENT = 50;
    int    NUM_CANDIDATES_FROM_TREE = 10;

    double SEARCH_RATIO = 0.1;
    double SC_DIST_THRES = 0.13; // 0.1-0.2 typical for 20x60 polar context.

    int    TREE_MAKING_PERIOD_ = 5;
    int    tree_making_period_conter = 0;

    // data
    std::vector<double> polarcontexts_timestamp_; // optional.
    std::vector<Eigen::MatrixXd> polarcontexts_;
    std::vector<Eigen::MatrixXd> polarcontext_invkeys_;
    std::vector<Eigen::MatrixXd> polarcontext_vkeys_;

    KeyMat polarcontext_invkeys_mat_;
    KeyMat polarcontext_invkeys_to_search_;
    std::unique_ptr<InvKeyTree> polarcontext_tree_;

}; // SCManager