/*
	FILE: dynamicESDFMap.cpp
	--------------------------------------
	definition of dynamic ESDF map
*/
#include <map_manager/dynamicESDFMap.h>
#include <cmath>

namespace mapManager{
	dynamicESDFMap::dynamicESDFMap(){
		this->ns_ = "dynamic_esdf_map";
		this->hint_ = "[dynamicESDFMap]";
	}

	dynamicESDFMap::dynamicESDFMap(const ros::NodeHandle& nh, bool freeMap){
		this->ns_ = "dynamic_esdf_map";
		this->hint_ = "[dynamicESDFMap]";
		this->dynamicMap::initMap(nh, freeMap);
		this->localBoundMin_ = this->mapVoxelMin_;
		this->localBoundMax_ = this->mapVoxelMax_ - Eigen::Vector3i::Ones();
		this->position_.setZero();
		this->initESDFParam();
		this->esdfNeedUpdate_ = true;
		this->registerESDFPub();
		this->registerESDFCallback();
	}

	dynamicESDFMap::~dynamicESDFMap(){
		this->esdfTimer_.stop();
		this->esdfPubTimer_.stop();
	}

	void dynamicESDFMap::initMap(const ros::NodeHandle& nh, bool freeMap){
		this->dynamicMap::initMap(nh, freeMap);
		this->hint_ = "[dynamicESDFMap]";
		this->localBoundMin_ = this->mapVoxelMin_;
		this->localBoundMax_ = this->mapVoxelMax_ - Eigen::Vector3i::Ones();
		this->position_.setZero();
		this->initESDFParam();
		this->esdfNeedUpdate_ = true;
		this->registerESDFPub();
		this->registerESDFCallback();
	}

	void dynamicESDFMap::initESDFParam(){
		int reservedSize = this->occupancy_.size();
		if (reservedSize <= 0){
			ROS_WARN("[dynamicESDFMap]: Invalid occupancy size, ESDF buffers are not initialized.");
			this->esdfTemp1_.clear();
			this->esdfTemp2_.clear();
			this->esdfDistancePos_.clear();
			this->esdfDistanceNeg_.clear();
			this->esdfDistance_.clear();
			return;
		}
		this->esdfTemp1_.resize(reservedSize, 0);
		this->esdfTemp2_.resize(reservedSize, 0);
		this->esdfDistancePos_.resize(reservedSize, 10000);
		this->esdfDistanceNeg_.resize(reservedSize, 10000);
		this->esdfDistance_.resize(reservedSize, 10000);
	}

	void dynamicESDFMap::registerESDFPub(){
		this->esdfPub_ = this->nh_.advertise<sensor_msgs::PointCloud2>(this->ns_ + "/esdf", 10);
	}

	void dynamicESDFMap::registerESDFCallback(){
		this->esdfTimer_ = this->nh_.createTimer(ros::Duration(0.05), &dynamicESDFMap::updateESDFCB, this);
		this->esdfPubTimer_ = this->nh_.createTimer(ros::Duration(0.05), &dynamicESDFMap::ESDFPubCB, this);
	}

	void dynamicESDFMap::updateESDFCB(const ros::TimerEvent& ){
		if (not this->esdfNeedUpdate_){
			return;
		}
		ros::Time startTime, endTime;
		startTime = ros::Time::now();
		this->updateESDF3D();
		endTime = ros::Time::now();
		if (this->verbose_){
			cout << this->hint_ << ": ESDF update time: " << (endTime - startTime).toSec() << " s." << endl;
		}
		this->esdfNeedUpdate_ = false;
	}

	void dynamicESDFMap::updateESDF3D(){
		if (this->esdfDistance_.empty() || this->mapVoxelMax_(0) <= 0 || this->mapVoxelMax_(1) <= 0 || this->mapVoxelMax_(2) <= 0){
			return;
		}

		Eigen::Vector3i minRange = this->localBoundMin_;
		Eigen::Vector3i maxRange = this->localBoundMax_;
		if ((maxRange - minRange).norm() == 0){
			minRange = this->mapVoxelMin_;
			maxRange = this->mapVoxelMax_ - Eigen::Vector3i::Ones();
		}
		this->boundIndex(minRange);
		this->boundIndex(maxRange);
		if (maxRange(0) < minRange(0) || maxRange(1) < minRange(1) || maxRange(2) < minRange(2)){
			return;
		}

		// positive DT
		for (int x=minRange(0); x<=maxRange(0); ++x){
			for (int y=minRange(1); y<=maxRange(1); ++y){
		  		this->fillESDF([&](int z){return this->occupancyInflated_[this->indexToAddress(x, y, z)] == true ? 0 : std::numeric_limits<double>::max();},
		      			 [&](int z, double val) {this->esdfTemp1_[this->indexToAddress(x, y, z)] = val;}, minRange(2), maxRange(2), 2);
			}
		}

		for (int x=minRange(0); x<=maxRange(0); ++x){
			for (int z=minRange(2); z<=maxRange(2); ++z){
				this->fillESDF([&](int y){return this->esdfTemp1_[this->indexToAddress(x, y, z)];},
					     [&](int y, double val){this->esdfTemp2_[this->indexToAddress(x, y, z)]=val;}, minRange(1), maxRange(1), 1);
			}
		}

		for (int y=minRange(1); y<=maxRange(1); ++y){
			for (int z=minRange(2); z<=maxRange(2); ++z){
		  		this->fillESDF([&](int x) {return this->esdfTemp2_[this->indexToAddress(x, y, z)];},
		           		 	   [&](int x, double val){this->esdfDistancePos_[indexToAddress(x, y, z)]=this->mapRes_ * std::sqrt(val);}, minRange(0), maxRange(0), 0);
			}
		}

		// negative DT
		for (int x=minRange(0); x<=maxRange(0); ++x){
			for (int y=minRange(1); y<=maxRange(1); ++y){
				this->fillESDF([&](int z){return this->occupancyInflated_[this->indexToAddress(x, y, z)] == false ? 0 : std::numeric_limits<double>::max();},
		  		[&](int z, double val){this->esdfTemp1_[this->indexToAddress(x, y, z)]=val;}, minRange(2), maxRange(2), 2);
			}
		}

		for (int x=minRange(0); x<=maxRange(0); ++x){
			for (int z=minRange(2); z<=maxRange(2); ++z){
				this->fillESDF([&](int y) {return this->esdfTemp1_[this->indexToAddress(x, y, z)];},
		       				   [&](int y, double val){this->esdfTemp2_[this->indexToAddress(x, y, z)]=val;}, minRange(1), maxRange(1), 1);
			}
		}

		for (int y=minRange(1); y<=maxRange(1); ++y){
			for (int z=minRange(2); z<=maxRange(2); ++z){
				this->fillESDF([&](int x){return this->esdfTemp2_[this->indexToAddress(x, y, z)];},
		       				   [&](int x, double val){this->esdfDistanceNeg_[this->indexToAddress(x, y, z)]=this->mapRes_ * std::sqrt(val);}, minRange(0), maxRange(0), 0);
			}
		}

		// combine positive and negative DT
		for (int x=minRange(0); x<=maxRange(0); ++x){
			for (int y=minRange(1); y<=maxRange(1); ++y){
				for (int z=minRange(2); z<=maxRange(2); ++z){
					int idx = this->indexToAddress(x, y, z);
					this->esdfDistance_[idx] = this->esdfDistancePos_[idx];

					if (this->esdfDistanceNeg_[idx] > 0.0){
				  		this->esdfDistance_[idx] += (-this->esdfDistanceNeg_[idx] + this->mapRes_);
					}
				}
			}
		}
	}

	template <typename F_get_val, typename F_set_val>
	void dynamicESDFMap::fillESDF(F_get_val f_get_val, F_set_val f_set_val, int start, int end, int dim){
		if (start > end){
			return;
		}

		const int n = end - start + 1;
		std::vector<int> v(n, start);
		std::vector<double> z(n + 1, std::numeric_limits<double>::max());

		int k = 0;
		v[0] = start;
		z[0] = -std::numeric_limits<double>::max();
		z[1] = std::numeric_limits<double>::max();

		for (int q = start + 1; q <= end; ++q) {
			double s = 0.0;
			while (true) {
				int vk = v[k];
				s = ((f_get_val(q) + q * q) - (f_get_val(vk) + vk * vk)) / (2.0 * (q - vk));
				if (s > z[k]) {
					break;
				}
				if (k == 0) {
					break;
				}
				--k;
			}

			++k;
			v[k] = q;
			z[k] = s;
			z[k + 1] = std::numeric_limits<double>::max();
		}

		k = 0;
		for (int q = start; q <= end; ++q) {
			while (z[k + 1] < q) {
				++k;
			}
			double val = (q - v[k]) * (q - v[k]) + f_get_val(v[k]);
			f_set_val(q, val);
		}
	}

	double dynamicESDFMap::getDistance(const Eigen::Vector3d& pos){
		if (!std::isfinite(pos(0)) || !std::isfinite(pos(1)) || !std::isfinite(pos(2))){
			return 0.0;
		}
		Eigen::Vector3i idx;
		this->posToIndex(pos, idx);
		return this->getDistance(idx);
	}

	double dynamicESDFMap::getDistance(const Eigen::Vector3i& idx){
		if (this->esdfDistance_.empty()){
			return 0.0;
		}
        
		Eigen::Vector3i idx1 = idx;
		this->boundIndex(idx1);
		int address = this->indexToAddress(idx1);
		if (address < 0 || address >= (int)this->esdfDistance_.size()){
			return 0.0;
		}
        
		return this->esdfDistance_[address];
	}

	inline double dynamicESDFMap::getDistanceTrilinear(const Eigen::Vector3d& pos){
		if (not this->isInMap(pos)){
			return 0;
		}
		Eigen::Vector3d posMinus = pos - 0.5 * this->mapRes_ * Eigen::Vector3d::Ones();
		Eigen::Vector3i idxMinus;
		Eigen::Vector3d idxMinusPos, diff;
		this->posToIndex(posMinus, idxMinus);
		this->indexToPos(idxMinus, idxMinusPos);

		diff = (pos - idxMinusPos) * this->mapRes_;

		double values[2][2][2];
		for (int x=0; x<2; ++x){
			for (int y=0; y<2; ++y){
				for (int z=0; z<2; ++z){
					Eigen::Vector3i currIdx = idxMinus + Eigen::Vector3i(x, y, z);
					values[x][y][z] = this->getDistance(currIdx);
				}
			}
		}

		// interpolation for distance
		double v00 = (1 - diff[0]) * values[0][0][0] + diff[0] * values[1][0][0];
		double v01 = (1 - diff[0]) * values[0][0][1] + diff[0] * values[1][0][1];
		double v10 = (1 - diff[0]) * values[0][1][0] + diff[0] * values[1][1][0];
		double v11 = (1 - diff[0]) * values[0][1][1] + diff[0] * values[1][1][1];
		double v0 = (1 - diff[1]) * v00 + diff[1] * v10;
		double v1 = (1 - diff[1]) * v01 + diff[1] * v11;
		double dist = (1 - diff[2]) * v0 + diff[2] * v1;
		return dist;
	}

	inline double dynamicESDFMap::getDistanceWithGradTrilinear(const Eigen::Vector3d& pos, Eigen::Vector3d& grad){
		if (not this->isInMap(pos)){
			return 0;
		}
		Eigen::Vector3d posMinus = pos - 0.5 * this->mapRes_ * Eigen::Vector3d::Ones();
		Eigen::Vector3i idxMinus;
		Eigen::Vector3d idxMinusPos, diff;
		this->posToIndex(posMinus, idxMinus);
		this->indexToPos(idxMinus, idxMinusPos);

		diff = (pos - idxMinusPos) * this->mapRes_;

		double values[2][2][2];
		for (int x=0; x<2; ++x){
			for (int y=0; y<2; ++y){
				for (int z=0; z<2; ++z){
					Eigen::Vector3i currIdx = idxMinus + Eigen::Vector3i(x, y, z);
					values[x][y][z] = this->getDistance(currIdx);
				}
			}
		}

		// interpolation for distance
		double v00 = (1 - diff[0]) * values[0][0][0] + diff[0] * values[1][0][0];
		double v01 = (1 - diff[0]) * values[0][0][1] + diff[0] * values[1][0][1];
		double v10 = (1 - diff[0]) * values[0][1][0] + diff[0] * values[1][1][0];
		double v11 = (1 - diff[0]) * values[0][1][1] + diff[0] * values[1][1][1];
		double v0 = (1 - diff[1]) * v00 + diff[1] * v10;
		double v1 = (1 - diff[1]) * v01 + diff[1] * v11;
		double dist = (1 - diff[2]) * v0 + diff[2] * v1;

		// intepolation for gradient
		double mapResInv = 1.0/this->mapRes_;
		grad(2) = (v1 - v0) * mapResInv;
		grad(1) = ((1 - diff[2]) * (v10 - v00) + diff[2] * (v11 - v01)) * mapResInv;
		grad(0) = (1 - diff[2]) * (1 - diff[1]) * (values[1][0][0] - values[0][0][0]);
		grad(0) += (1 - diff[2]) * diff[1] * (values[1][1][0] - values[0][1][0]);
		grad(0) += diff[2] * (1 - diff[1]) * (values[1][0][1] - values[0][0][1]);
		grad(0) += diff[2] * diff[1] * (values[1][1][1] - values[0][1][1]);
		grad(0) *= mapResInv;

		return dist;
	}

	void dynamicESDFMap::ESDFPubCB(const ros::TimerEvent& ){
		this->publishESDF();
	}

	void dynamicESDFMap::publishESDF(){
		if (this->esdfDistance_.empty() || this->mapVoxelMax_(0) <= 0 || this->mapVoxelMax_(1) <= 0 || this->mapVoxelMax_(2) <= 0){
			return;
		}

		double dist;
		pcl::PointCloud<pcl::PointXYZI> cloud;
		pcl::PointXYZI pt;

		const double minDist = 0.0;
		const double maxDist = 5.0;

		Eigen::Vector3i minRange = this->localBoundMin_;
		Eigen::Vector3i maxRange = this->localBoundMax_;
		if ((maxRange - minRange).norm() == 0){
			minRange = this->mapVoxelMin_;
			maxRange = this->mapVoxelMax_ - Eigen::Vector3i::Ones();
		}
		this->boundIndex(minRange);
		this->boundIndex(maxRange);
		if (maxRange(0) < minRange(0) || maxRange(1) < minRange(1) || maxRange(2) < minRange(2)){
			return;
		}

		const int xSpan = maxRange(0) - minRange(0) + 1;
		const int ySpan = maxRange(1) - minRange(1) + 1;
		if (xSpan > 0 && ySpan > 0){
			cloud.reserve((size_t)xSpan * (size_t)ySpan);
		}

		Eigen::Vector3d pos;
		double height = this->position_(2);
		if (not std::isfinite(height)){
			height = this->groundHeight_ + this->mapRes_;
		}
		for (int x=minRange(0); x<=maxRange(0); ++x){
			for (int y=minRange(1); y<=maxRange(1); ++y){
				this->indexToPos(Eigen::Vector3i(x, y, 1), pos);
				pos(2) = height;

				dist = this->getDistance(pos);
				dist = std::min(dist, maxDist);
				dist = std::max(dist, minDist);

				pt.x = pos(0);
				pt.y = pos(1);
				pt.z = height;
				pt.intensity = (dist - minDist)/(maxDist - minDist);
				cloud.push_back(pt);
			}
		}

		cloud.width = cloud.points.size();
		cloud.height = 1;
		cloud.is_dense = true;
		cloud.header.frame_id = "map";
		sensor_msgs::PointCloud2 cloud_msg;
		pcl::toROSMsg(cloud, cloud_msg);

		this->esdfPub_.publish(cloud_msg);
	}
}
