#include "PointCloudIndex.h"

#include <iostream>//供 std::cout 和 std::cerr，用来向控制台输出信息
#include <cstddef>
#include <lasreader.hpp>//提供打开和读取 LAS 文件的工具
#include <pcl/console/print.h>//提供pcl自己的打印函数
#include <pcl/point_cloud.h>//提供 pcl::PointXYZ

//int返回要把0/1传给调用者，main里只有return1才工作
int PointCloudIndex::buildIndex(const char* lasPath, const boost::filesystem::path& indexDir)//更改为函数形式lasPath 是要读的 LAS 文件，indexDir 是要写入的索引目录
{
	LASreadOpener opener;   //创建一个LASreaderOpener类的opener对象
	opener.set_file_name(lasPath);

	LASreader* reader = opener.open();
	if (!reader)
	{
		std::cerr << "Could not open the LAS file.\n";
		return 1;
	}

	pcl::console::print_info("PCL is ready.\n");
	std::cout << "LAS points: " << reader->npoints << '\n';

	//用 LASlib 读取 LAS 文件，把每个点转成 PCL 的 pcl::PointXYZ
	pcl::PointCloud<pcl::PointXYZ> cloud;
	cloud.reserve(static_cast<std::size_t>(reader->npoints));//强制转换类型 reader->npoints 本来就是一个已经存在的数字（从 LAS 文件头里读出来的 3,591,659

	// 在转换时先减去 LAS 文件头里的坐标偏移量再存进pcl::PointCloud
	const double originX = reader->header.x_offset;//从文件头读出基准点
	const double originY = reader->header.y_offset;
	const double originZ = reader->header.z_offset;

	while (reader->read_point())//读一个点 读到了进入循环直到读不到
	{
		pcl::PointXYZ point;
		point.x = static_cast<float>(reader->get_x() - originX);
		point.y = static_cast<float>(reader->get_y() - originY);
		point.z = static_cast<float>(reader->get_z() - originZ);

		cloud.push_back(point);//point这个点复制一份，追加到 cloud 里所有点的最后面
	}

	std::cout << "PCL cloud points: " << cloud.size() << '\n';


	// 点已经减过原点，所以树的边界也要减去同一个原点。
	const Eigen::Vector3d treeMin(
		reader->header.min_x - originX - 0.1,//-0.1防浮点误差
		reader->header.min_y - originY - 0.1,
		reader->header.min_z - originZ - 0.1);

	const Eigen::Vector3d treeMax(
		reader->header.max_x - originX + 0.1,
		reader->header.max_y - originY + 0.1,
		reader->header.max_z - originZ + 0.1);

	reader->close();//关闭 LAS 文件
	delete reader;//释放 new 出来的 LASreader 对象


	if (boost::filesystem::exists(indexDir))
	{
		std::cerr << "Index directory already exists.\n";
		return 1;
	}

	// 创建外存八叉树，指定边界和叶子节点大小
	const double targetLeafSize = 5.0;
	Octree tree(treeMin,
		treeMax,
		targetLeafSize,
		indexDir / "tree.oct_idx",//把上面地址交给pcl
		"LOCAL_XYZ");//坐标系名称，LOCAL_XYZ表示局部坐标系，点云坐标是相对于原点的局部坐标
	//PCL 的构造函数
	/*OutofcoreOctreeBase (const Eigen::Vector3d& min, const Eigen::Vector3d& max,
	const double resolution_arg,
		const boost::filesystem::path& root_node_name,
		const std::string& coord_sys);*/

	const auto written = tree.addDataToLeaf_and_genLOD(cloud.points);//把点分到 LOD 各层
	std::cout << "Points written: " << written << '\n';
	std::cout << "Tree depth: " << tree.getDepth() << '\n';

	return written == cloud.size() ? 0 : 1;
}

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
