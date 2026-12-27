#pragma once
#include "sfm/observation_journal.hpp"
#include "sfm/replay_control.hpp"
#include <condition_variable>
#include <deque>
#include <thread>
#include <algorithm>
#include <memory>

namespace sfm {
class ObservationPrefetch {
  struct Item {ObservationRecord record;size_t bytes;};
  const std::vector<ObservationJournal::Entry>&entries_;
  size_t offset_,capacity_,budget_,queued_bytes_{};
  std::shared_ptr<ReplayControl> control_;
  std::mutex mutex_;
  std::condition_variable ready_;
  std::deque<Item> queue_;
  bool stopped_{},done_{};
  std::exception_ptr error_;
  std::thread reader_;
  static size_t bytes(const ObservationRecord&r) {
    size_t size=r.embeddings.size()*sizeof(float)+r.confidence.size()*sizeof(float)+r.prior_regions.size()*sizeof(uint32_t);
    for(const auto&image:{r.bgr,r.depth,r.weight,r.source,r.prediction,r.regions,r.labels})size+=image.total()*image.elemSize();
    return size;
  }
  bool stopping()const{return stopped_ || (control_ && control_->cancelled());} // mutex held
  template<class Predicate>void wait(std::unique_lock<std::mutex>&lock,Predicate predicate) {
    // Cancellation is observed even when both sides are waiting. No node
    // callback or lifetime-sensitive notifier is stored in the shared control.
    while(!stopping() && !predicate())ready_.wait_for(lock,std::chrono::milliseconds(20));
    if(control_)control_->checkpoint();
  }
  ObservationRecord read(const ObservationJournal::Entry&entry) {
    if(control_)control_->checkpoint();auto started=std::chrono::steady_clock::now();
    auto record=ObservationJournal::read(entry);
    if(control_) {control_->read(std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count());control_->checkpoint();}
    return record;
  }
  void produce()noexcept {
    try {
      for(size_t i=offset_;i<entries_.size();++i) {
        {
          std::unique_lock<std::mutex> lock(mutex_);wait(lock,[&]{return queue_.size()<capacity_ && queued_bytes_<budget_;});
          if(stopping())break;
        }
        auto record=read(entries_[i]);size_t size=bytes(record);
        {
          std::unique_lock<std::mutex> lock(mutex_);
          // A single large observation may enter an empty queue. Schema limits
          // still bound it; otherwise the queue respects both byte/count caps.
          wait(lock,[&]{return queue_.size()<capacity_ && (queue_.empty() || size<=budget_-std::min(budget_,queued_bytes_));});
          if(stopping())break;
          queued_bytes_+=size;queue_.push_back({std::move(record),size});
          if(control_)control_->queue(queued_bytes_,queue_.size());
        }
        ready_.notify_all();
      }
    }catch(...) {std::lock_guard<std::mutex> lock(mutex_);error_=std::current_exception();}
    {std::lock_guard<std::mutex> lock(mutex_);done_=true;}ready_.notify_all();
  }
public:
  ObservationPrefetch(const std::vector<ObservationJournal::Entry>&entries,size_t offset,size_t capacity,size_t budget,
      std::shared_ptr<ReplayControl>control={}):entries_(entries),offset_(offset),capacity_(capacity),budget_(budget),control_(std::move(control)) {
    if(offset>entries.size() || capacity>16 || (capacity && !budget))throw std::invalid_argument("Invalid replay prefetch bounds");
    if(capacity_)reader_=std::thread([this]{produce();});
  }
  ObservationPrefetch(const ObservationPrefetch&)=delete;
  ObservationPrefetch&operator=(const ObservationPrefetch&)=delete;
  ~ObservationPrefetch() {
    {std::lock_guard<std::mutex> lock(mutex_);stopped_=true;}ready_.notify_all();
    if(reader_.joinable())reader_.join();
  }
  ObservationRecord next() {
    if(!capacity_) {
      if(offset_>=entries_.size())throw std::out_of_range("Replay observation stream exhausted");
      return read(entries_[offset_++]);
    }
    auto started=std::chrono::steady_clock::now();
    std::unique_lock<std::mutex> lock(mutex_);wait(lock,[&]{return !queue_.empty() || done_;});
    if(control_)control_->wait(std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count());
    if(queue_.empty()) {if(error_)std::rethrow_exception(error_);throw std::out_of_range("Replay observation stream exhausted");}
    auto item=std::move(queue_.front());queue_.pop_front();queued_bytes_-=item.bytes;
    lock.unlock();ready_.notify_all();return std::move(item.record);
  }
};
}
