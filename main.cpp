#include <iostream>  //供 std::cout 和 std::cerr，用来向控制台输出信息
#include <lasreader.hpp>  //提供打开和读取 LAS 文件的工具
#include <pcl/console/print.h>  //提供pcl自己的打印函数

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

	reader->close();
	delete reader;
	return 0;

}