#include <iostream>  //供 std::cout 和 std::cerr，用来向控制台输出信息
#include <lasreader.hpp>  //提供打开和读取 LAS 文件的工具
#include <pcl/console/print.h>  //提供pcl自己的打印函数

#include <cstddef>//需要用到std::size_t，这里用它表示容器的大小
#include <pcl/point_cloud.h>//提供 pcl::PointXYZ
#include <pcl/point_types.h>//提供 提供 pcl::PointCloud

int main() {
	LASreadOpener opener;   //创建一个LASreaderOpener类的opener对象
	opener.set_file_name(R"(D:\LAS\13_217966_218065_Ocean_proj.las)");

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



	reader->close();
	delete reader;
	return 0;

}