// Offline byte contract harness: files only, no ROS graph or vehicle commands.
#include "compressor.cpp"
#include <iostream>
int main(int argc,char **argv) {
  try {
    if(argc<3)return 2;
    std::unique_ptr<rosbag2_compression::BaseCompressorInterface> compressor;
    if(std::string(argv[1])=="stock")
      compressor=std::make_unique<rosbag2_compression_zstd::ZstdCompressor>();
    else compressor=std::make_unique<edgenode_d_capture::Compressor>();
    for(int i=2;i<argc;++i)std::cout<<compressor->compress_uri(argv[i])<<std::endl;
  } catch(const std::exception &error) {std::cerr<<error.what()<<std::endl;return 1;}
}
