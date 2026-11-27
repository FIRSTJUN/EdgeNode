// D capture only. Original sensor/CDR/SQLite bytes and system ROS stay unchanged.
#include <fstream>
#include <memory>
#include <stdexcept>
#include <vector>
#include <zstd.h>
#include <pluginlib/class_list_macros.hpp>
#include <rosbag2_compression/base_compressor_interface.hpp>
#include <rosbag2_compression_zstd/zstd_compressor.hpp>
#include <rosbag2_compression_zstd/zstd_decompressor.hpp>

namespace edgenode_d_capture {
class Compressor : public rosbag2_compression::BaseCompressorInterface {
 public:
  std::string get_compression_identifier() const override {return "zstd";}
  void compress_serialized_bag_message(rosbag2_storage::SerializedBagMessage * message) override {
    rosbag2_compression_zstd::ZstdCompressor original;
    original.compress_serialized_bag_message(message);
  }
  std::string compress_uri(const std::string & uri) override {
    std::ifstream input(uri,std::ios::binary);
    const auto target=uri+".zstd";
    std::ofstream output(target,std::ios::binary);
    if(!input || !output)throw std::runtime_error("D capture file open failed");
    std::unique_ptr<ZSTD_CCtx,decltype(&ZSTD_freeCCtx)> context(ZSTD_createCCtx(),ZSTD_freeCCtx);
    if(!context)throw std::bad_alloc();
    // Closed D SQLite benchmarks: level 1 preserves every byte while reducing
    // recorder CPU. Keep the complete-frame/empty-EOF contract unchanged.
    const auto configured=ZSTD_CCtx_setParameter(context.get(),ZSTD_c_compressionLevel,1);
    if(ZSTD_isError(configured))throw std::runtime_error(ZSTD_getErrorName(configured));
    std::vector<char> incoming(ZSTD_CStreamInSize()),outgoing(ZSTD_CStreamOutSize());
    for(;;) {
      input.read(incoming.data(),incoming.size());
      if(input.bad())throw std::runtime_error("D capture source read failed");
      ZSTD_inBuffer in{incoming.data(),static_cast<size_t>(input.gcount()),0};
      const auto mode=input.eof()?ZSTD_e_end:ZSTD_e_continue;
      size_t remaining;
      do {
        ZSTD_outBuffer out{outgoing.data(),outgoing.size(),0};
        remaining=ZSTD_compressStream2(context.get(),&out,&in,mode);
        if(ZSTD_isError(remaining))throw std::runtime_error(ZSTD_getErrorName(remaining));
        output.write(outgoing.data(),out.pos);
        if(!output)throw std::runtime_error("D capture archive write failed");
      } while(in.pos<in.size || (mode==ZSTD_e_end && remaining!=0));
      // Even an empty final read MUST send ZSTD_e_end. Each file gets a fresh
      // context, so a failed file cannot contaminate the next SQLite frame.
      if(mode==ZSTD_e_end)break;
    }
    output.flush();
    if(!output)throw std::runtime_error("D capture archive flush failed");
    output.close();
    if(output.fail())throw std::runtime_error("D capture archive close failed");
    return target;
  }
};
class Decompressor : public rosbag2_compression_zstd::ZstdDecompressor {};
}
PLUGINLIB_EXPORT_CLASS(edgenode_d_capture::Compressor,rosbag2_compression::BaseCompressorInterface)
PLUGINLIB_EXPORT_CLASS(edgenode_d_capture::Decompressor,rosbag2_compression::BaseDecompressorInterface)
