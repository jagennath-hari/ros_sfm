#pragma once
#include "sfm/pose_corrections.hpp"
#include <opencv2/core.hpp>
#include <zlib.h>
#ifdef SFM_WITH_LIBDEFLATE
#include <libdeflate.h>
#endif
#include <bit>
#include <new>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

namespace sfm {
struct ObservationRecord {
  uint32_t embedding_dimension{512};
  int64_t stamp{};Eigen::Isometry3d original_pose{Eigen::Isometry3d::Identity()};
  double fx{},fy{},cx{},cy{};std::string camera_frame;
  cv::Mat bgr,depth,weight,source,prediction,regions,labels;
  std::vector<float> embeddings,confidence;std::vector<uint32_t> prior_regions;
};
namespace journal_detail {
// Compatible with existing zlib-wrapped records. Each replay reader owns its
// decoder; SIMD decompression and CRC avoid changing the on-disk schema.
inline void decompress(const uint8_t*compressed,size_t size,uint8_t*data,size_t expected,uint32_t checksum) {
#ifdef SFM_WITH_LIBDEFLATE
  struct Decoder {
    libdeflate_decompressor*value{libdeflate_alloc_decompressor()};
    Decoder(){if(!value)throw std::bad_alloc{};}
    ~Decoder(){libdeflate_free_decompressor(value);}
  };
  thread_local Decoder decoder;
  size_t consumed{},written{};
  if(libdeflate_zlib_decompress_ex(decoder.value,compressed,size,data,expected,&consumed,&written)!=LIBDEFLATE_SUCCESS ||
      consumed!=size || written!=expected || libdeflate_crc32(0,data,expected)!=checksum)
    throw std::runtime_error("Observation cache checksum/decompression failed");
#else
  uLongf length=expected;
  if(uncompress(data,&length,compressed,size)!=Z_OK || length!=expected || crc32(0,data,expected)!=checksum)
    throw std::runtime_error("Observation cache checksum/decompression failed");
#endif
}
struct Writer {
  std::vector<uint8_t> data;
  template<class T>void put(const T&value){static_assert(std::is_trivially_copyable_v<T>);auto p=reinterpret_cast<const uint8_t*>(&value);data.insert(data.end(),p,p+sizeof(T));}
  template<class T>void array(const T*pointer,size_t count){put(uint64_t(count));if(count){auto p=reinterpret_cast<const uint8_t*>(pointer);data.insert(data.end(),p,p+count*sizeof(T));}}
  void mat(const cv::Mat&value){put(int32_t(value.rows));put(int32_t(value.cols));put(int32_t(value.type()));auto contiguous=value.isContinuous()?value:value.clone();array(contiguous.data,contiguous.total()*contiguous.elemSize());}
};
struct Reader {
  const std::vector<uint8_t>&data;size_t offset{};
  template<class T>T get(){if(sizeof(T)>data.size()-offset)throw std::runtime_error("Truncated observation");T value;std::memcpy(&value,data.data()+offset,sizeof(T));offset+=sizeof(T);return value;}
  template<class T>std::vector<T> array(size_t maximum){auto count=get<uint64_t>();if(count>maximum || count>(data.size()-offset)/sizeof(T))throw std::runtime_error("Invalid observation array length");std::vector<T> out(count);if(count)std::memcpy(out.data(),data.data()+offset,count*sizeof(T));offset+=count*sizeof(T);return out;}
  cv::Mat mat(){
    int rows=get<int32_t>(),cols=get<int32_t>(),type=get<int32_t>();auto count=get<uint64_t>();
    if(count>256u<<20 || count>data.size()-offset)throw std::runtime_error("Invalid cached image length");
    if(rows==0 && cols==0 && count==0)return {};
    if(rows<=0 || cols<=0 || rows>8192 || cols>8192 ||
       (type!=CV_8UC1 && type!=CV_8UC3 && type!=CV_16UC1 && type!=CV_32FC1))throw std::runtime_error("Invalid cached image shape/type");
    if(size_t(rows)*cols*CV_ELEM_SIZE(type)!=count)throw std::runtime_error("Cached image byte count mismatch");
    // Copy directly out of the decoded record; avoid allocating and copying
    // a temporary byte vector for every image in every replayed observation.
    cv::Mat out(rows,cols,type);std::memcpy(out.data,data.data()+offset,count);offset+=count;return out;
  }
};
}

// Files are immutable after append, so background replay never reads partially
// written observations. Only compressed records and a small index persist in RAM.
class ObservationJournal {
public:
  struct Entry {std::filesystem::path path;int64_t stamp{};};
private:
  std::filesystem::path directory_;uint64_t maximum_,bytes_{};std::vector<Entry> entries_;
public:
  ObservationJournal(std::filesystem::path directory,uint64_t maximum):directory_(std::move(directory)),maximum_(maximum) {
    if constexpr(std::endian::native!=std::endian::little)throw std::runtime_error("Observation cache currently requires a little-endian host");
    if(!maximum || std::filesystem::exists(directory_))throw std::invalid_argument("Observation cache must be a fresh directory with a positive byte budget");
    std::filesystem::create_directories(directory_);
  }
  const auto&entries()const{return entries_;}
  uint64_t bytes()const{return bytes_;}
  const auto&directory()const{return directory_;}
  void append(const ObservationRecord&record) {
    if(record.camera_frame.size()>4096 || record.confidence.size()>4096 || record.embedding_dimension<1 || record.embedding_dimension>4096 || record.embeddings.size()!=record.confidence.size()*record.embedding_dimension ||
       record.prior_regions.size()!=record.confidence.size() || (!entries_.empty() && record.stamp<=entries_.back().stamp))
      throw std::invalid_argument("Observation metadata exceeds the cache schema or timestamps do not increase");
    for(const auto&mat:{record.bgr,record.depth,record.weight,record.source,record.prediction,record.regions,record.labels})
      if(!mat.empty() && (mat.rows>8192 || mat.cols>8192 || (mat.type()!=CV_8UC1 && mat.type()!=CV_8UC3 && mat.type()!=CV_16UC1 && mat.type()!=CV_32FC1)))
        throw std::invalid_argument("Observation image shape/type exceeds the cache schema");
    using namespace journal_detail;Writer w;w.put(record.stamp);for(int i=0;i<16;++i)w.put(record.original_pose.matrix().data()[i]);
    for(double value:{record.fx,record.fy,record.cx,record.cy})w.put(value);
    w.array(record.camera_frame.data(),record.camera_frame.size());
    for(const auto&mat:{record.bgr,record.depth,record.weight,record.source,record.regions,record.labels})w.mat(mat);
    // Predictions equal merged depth except at measured pixels. Store those
    // exceptions losslessly instead of compressing a second dense float image.
    cv::Mat exceptions;
    if(!record.prediction.empty()) {
      exceptions=cv::Mat::zeros(record.prediction.size(),CV_32FC1);
      for(int y=0;y<exceptions.rows;++y)for(int x=0;x<exceptions.cols;++x)if(record.source.at<uint8_t>(y,x)&1)
        exceptions.at<float>(y,x)=record.prediction.at<float>(y,x);
    }
    w.mat(exceptions);w.put(record.embedding_dimension);w.array(record.embeddings.data(),record.embeddings.size());w.array(record.confidence.data(),record.confidence.size());w.array(record.prior_regions.data(),record.prior_regions.size());
    if(w.data.size()>256u<<20)throw std::runtime_error("Observation exceeds the 256 MiB record limit");
    uLongf compressed_size=compressBound(w.data.size());std::vector<uint8_t> compressed(compressed_size);
    if(compress2(compressed.data(),&compressed_size,w.data.data(),w.data.size(),Z_BEST_SPEED)!=Z_OK)throw std::runtime_error("Cannot compress observation");
    Writer header;header.put(uint64_t(0x324c4e4a4d4653));header.put(uint64_t(w.data.size()));header.put(uint64_t(compressed_size));
    header.put(uint32_t(crc32(0,w.data.data(),w.data.size())));
    uint64_t size=header.data.size()+compressed_size;
    if(size>maximum_-bytes_)throw std::runtime_error("Observation cache byte budget exceeded; increase observation_cache_gib");
    std::ostringstream name;name<<"frame-"<<std::setw(8)<<std::setfill('0')<<entries_.size()<<".sfmz";
    auto target=directory_/name.str(),temporary=target;temporary+=".tmp";
    try {
      std::ofstream out(temporary,std::ios::binary);out.write(reinterpret_cast<const char*>(header.data.data()),header.data.size());out.write(reinterpret_cast<const char*>(compressed.data()),compressed_size);out.close();if(!out)throw std::runtime_error("Cannot write observation cache");
      std::filesystem::rename(temporary,target);
      std::ofstream index(directory_/"index.jsonl",std::ios::app);index<<"{\"frame\":"<<entries_.size()<<",\"stamp_ns\":"<<record.stamp<<",\"file\":\""<<name.str()<<"\",\"bytes\":"<<size<<"}\n";index.close();if(!index)throw std::runtime_error("Cannot append observation index");
    }catch(...){std::filesystem::remove(temporary);std::filesystem::remove(target);throw;}
    entries_.push_back({target,record.stamp});bytes_+=size;
  }
  static ObservationRecord read(const Entry&entry) {
    using namespace journal_detail;std::ifstream input(entry.path,std::ios::binary|std::ios::ate);
    if(!input || input.tellg()<28 || uint64_t(input.tellg())>300u<<20)throw std::runtime_error("Invalid observation cache file");
    auto size=size_t(input.tellg());input.seekg(0);std::vector<uint8_t> file(size);input.read(reinterpret_cast<char*>(file.data()),size);if(!input)throw std::runtime_error("Cannot read observation cache");
    Reader header{file};auto schema=header.get<uint64_t>();if(schema!=0x314c4e4a4d4653 && schema!=0x324c4e4a4d4653)throw std::runtime_error("Unsupported observation cache schema");
    auto raw=header.get<uint64_t>(),compressed=header.get<uint64_t>();auto checksum=header.get<uint32_t>();
    if(raw>256u<<20 || compressed!=file.size()-header.offset)throw std::runtime_error("Invalid compressed observation size");
    std::vector<uint8_t> data(raw);
    decompress(file.data()+header.offset,compressed,data.data(),data.size(),checksum);
    Reader r{data};ObservationRecord out;out.stamp=r.get<int64_t>();for(int i=0;i<16;++i)out.original_pose.matrix().data()[i]=r.get<double>();
    out.fx=r.get<double>();out.fy=r.get<double>();out.cx=r.get<double>();out.cy=r.get<double>();auto name=r.array<char>(4096);out.camera_frame.assign(name.begin(),name.end());
    out.bgr=r.mat();out.depth=r.mat();out.weight=r.mat();out.source=r.mat();out.regions=r.mat();out.labels=r.mat();auto exceptions=r.mat();
    if(!exceptions.empty()) {
      if(exceptions.type()!=CV_32FC1 || out.depth.type()!=CV_32FC1 || exceptions.size()!=out.depth.size() || out.source.type()!=CV_8UC1 || out.source.size()!=out.depth.size())throw std::runtime_error("Cached prediction exceptions have incompatible dimensions");
      out.prediction=out.depth.clone();
      for(int y=0;y<exceptions.rows;++y) {
        auto*prediction=out.prediction.ptr<float>(y);const auto*source=out.source.ptr<uint8_t>(y);const auto*values=exceptions.ptr<float>(y);
        for(int x=0;x<exceptions.cols;++x)if(source[x]&1)prediction[x]=values[x];
      }
    }
    if(schema==0x324c4e4a4d4653)out.embedding_dimension=r.get<uint32_t>();
    if(out.embedding_dimension<1 || out.embedding_dimension>4096)throw std::runtime_error("Invalid cached feature dimension");
    out.embeddings=r.array<float>(size_t(out.embedding_dimension)*4096);out.confidence=r.array<float>(4096);out.prior_regions=r.array<uint32_t>(4096);
    if(out.embeddings.size()!=out.confidence.size()*out.embedding_dimension || out.prior_regions.size()!=out.confidence.size() || r.offset!=data.size() || out.stamp!=entry.stamp || !out.original_pose.matrix().allFinite())throw std::runtime_error("Invalid cached observation metadata");
    return out;
  }
};
}
