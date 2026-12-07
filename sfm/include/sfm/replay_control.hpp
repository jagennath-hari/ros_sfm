#pragma once
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <mutex>
#include <string>

namespace sfm {
class ReplayCancelled final:public std::exception {
public:
  const char*what()const noexcept override{return "Reconstruction superseded";}
};
struct ReplayProgress {
  uint64_t revision{};
  size_t completed{},total{},peak_queue_bytes{},peak_queued{};
  double elapsed_seconds{},read_seconds{},geometry_seconds{},fusion_seconds{},finalization_seconds{},wait_seconds{};
  std::string stage{"starting"};
  bool cancelled{};
  double remainingSeconds()const {
    return completed && completed<total?elapsed_seconds*double(total-completed)/completed:-1.;
  }
};
// Shared control has no references to the live map or ROS node. Only immutable
// snapshots cross threads; a cancelled worker can never replace the live map.
class ReplayControl {
  using Clock=std::chrono::steady_clock;
  std::atomic<bool> cancelled_{};
  mutable std::mutex mutex_;
  ReplayProgress progress_;
  const Clock::time_point started_{Clock::now()};
  Clock::time_point last_report_{started_};
  const std::function<void(const ReplayProgress&)> reporter_;
public:
  ReplayControl(uint64_t revision,size_t total,std::function<void(const ReplayProgress&)> reporter={})
      :reporter_(std::move(reporter)) {progress_.revision=revision;progress_.total=total;}
  void cancel(){cancelled_.store(true,std::memory_order_relaxed);}
  bool cancelled()const{return cancelled_.load(std::memory_order_relaxed);}
  void checkpoint()const{if(cancelled())throw ReplayCancelled{};}
  ReplayProgress snapshot()const {
    std::lock_guard<std::mutex> lock(mutex_);auto result=progress_;
    result.elapsed_seconds=std::chrono::duration<double>(Clock::now()-started_).count();result.cancelled=cancelled();return result;
  }
  void report(bool force=false) {
    if(!reporter_)return;
    {
      std::lock_guard<std::mutex> lock(mutex_);auto now=Clock::now();
      if(!force && now-last_report_<std::chrono::seconds(2))return;
      last_report_=now;
    }
    reporter_(snapshot());
  }
  void stage(const std::string&name,bool force=false) {
    {std::lock_guard<std::mutex> lock(mutex_);progress_.stage=name;}report(force);
  }
  void total(size_t count){std::lock_guard<std::mutex> lock(mutex_);progress_.total=count;}
  void observation(size_t count,double geometry,double fusion) {
    {std::lock_guard<std::mutex> lock(mutex_);progress_.completed=count;progress_.geometry_seconds+=geometry;progress_.fusion_seconds+=fusion;}
    report();
  }
  void read(double seconds){std::lock_guard<std::mutex> lock(mutex_);progress_.read_seconds+=seconds;}
  void wait(double seconds){std::lock_guard<std::mutex> lock(mutex_);progress_.wait_seconds+=seconds;}
  void finalization(double seconds){std::lock_guard<std::mutex> lock(mutex_);progress_.finalization_seconds+=seconds;}
  void queue(size_t bytes,size_t count) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(bytes>progress_.peak_queue_bytes)progress_.peak_queue_bytes=bytes;
    if(count>progress_.peak_queued)progress_.peak_queued=count;
  }
};
}
