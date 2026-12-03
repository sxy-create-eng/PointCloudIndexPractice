#include "PointCloudIndex.h"


//查询函数
PointCloudIndex::PointVector PointCloudIndex ::queryPoints(//加上PointCloudIndex:类
	const Eigen::Vector3d& boxMin,
	const Eigen::Vector3d& boxMax,//查询范围
	std::uint64_t depth)const
{
	PointVector points;
	tree.queryBBIncludes(boxMin, boxMax, depth, points);//给出包围盒内所有点
	return points;
}


// 构造函数
PointCloudIndex::PointCloudIndex(
	const boost::filesystem::path& indexFile)
	: tree(indexFile, false)
{
}

// 获取树深度
std::uint64_t PointCloudIndex::getDepth() const
{
	return tree.getDepth();
}

// 获取边界框
bool PointCloudIndex::getBoundingBox(
	Eigen::Vector3d& boxMin,
	Eigen::Vector3d& boxMax) const
{
	return tree.getBoundingBox(boxMin, boxMax);
}
