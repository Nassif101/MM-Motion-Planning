// The worker pool for F2's seeds side by side (review plan item 2; design
// docs/superpowers/specs/2026-12-04-parallel-seed-bank-design.md, "Workers").
#include <gtest/gtest.h>

#include <atomic>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <stdexcept>
#include <thread>
#include <vector>

#include "mobile_manipulator_medium/dense_qp.hpp"
#include "mobile_manipulator_medium/seed_pool.hpp"

namespace mmd = mobile_manipulator_medium;
using Job = std::function<void(mmd::DenseQpSolver &, int)>;

namespace
{
std::unique_ptr<mmd::SeedPool> pool(int workers, mmd::DenseQpSolver ** first = nullptr)
{
  auto solver = mmd::make_dense_solver("daqp");
  if (first) *first = solver.get();
  return std::make_unique<mmd::SeedPool>(workers, std::move(solver), "daqp", mmd::DenseQpOptions{});
}

struct Record
{
  int index, worker;
  std::thread::id thread;
  const mmd::DenseQpSolver * solver;
};

std::vector<Record> run_recorded(mmd::SeedPool & p, int jobs)
{
  std::mutex m;
  std::vector<Record> out;
  std::vector<Job> js;
  for (int i = 0; i < jobs; ++i)
    js.push_back([&, i](mmd::DenseQpSolver & s, int w) {
      std::lock_guard<std::mutex> lock(m);
      out.push_back({i, w, std::this_thread::get_id(), &s});
    });
  p.run(js);
  return out;
}
}  // namespace

TEST(SeedPool, RunsEveryJobOnItsWorkerInOrder)
{
  auto p = pool(3);
  ASSERT_EQ(p->workers(), 3);
  const auto rec = run_recorded(*p, 8);
  ASSERT_EQ(rec.size(), 8u);
  std::map<int, std::vector<int>> by_worker;
  std::set<std::thread::id> threads;
  for (const auto & r : rec) {
    EXPECT_EQ(r.worker, r.index % 3) << "job " << r.index;
    by_worker[r.worker].push_back(r.index);
    threads.insert(r.thread);
    EXPECT_NE(r.thread, std::this_thread::get_id()) << "a job ran on the caller's thread";
  }
  for (const auto & [w, idx] : by_worker) EXPECT_TRUE(std::is_sorted(idx.begin(), idx.end())) << "worker " << w;
  EXPECT_EQ(threads.size(), 3u);
}

TEST(SeedPool, KeepsItsThreadsAcrossRuns)
{
  auto p = pool(3);
  std::map<int, std::thread::id> first, second;
  for (const auto & r : run_recorded(*p, 3)) first[r.worker] = r.thread;
  for (const auto & r : run_recorded(*p, 3)) second[r.worker] = r.thread;
  EXPECT_EQ(first, second);
}

TEST(SeedPool, EachWorkerHasItsOwnSolver)
{
  mmd::DenseQpSolver * injected = nullptr;
  auto p = pool(3, &injected);
  std::map<int, const mmd::DenseQpSolver *> solvers;
  for (const auto & r : run_recorded(*p, 6)) {
    const auto it = solvers.find(r.worker);
    if (it != solvers.end()) EXPECT_EQ(it->second, r.solver) << "worker " << r.worker << " changed solver";
    solvers[r.worker] = r.solver;
  }
  ASSERT_EQ(solvers.size(), 3u);
  EXPECT_EQ(solvers.at(0), injected) << "worker 0 owns the injected solver";
  EXPECT_NE(solvers.at(1), solvers.at(2));
  EXPECT_NE(solvers.at(0), solvers.at(1));
}

TEST(SeedPool, RethrowsTheLowestIndexExceptionAndStaysUsable)
{
  auto p = pool(2);
  std::atomic<int> ran{0};
  std::vector<Job> js;
  for (int i = 0; i < 5; ++i)
    js.push_back([&, i](mmd::DenseQpSolver &, int) {
      ++ran;
      if (i == 1) throw std::runtime_error("one");
      if (i == 3) throw std::runtime_error("three");
    });
  try {
    p->run(js);
    FAIL() << "no exception";
  } catch (const std::runtime_error & e) {
    EXPECT_STREQ(e.what(), "one");
  }
  EXPECT_EQ(ran.load(), 5) << "the other jobs still run";
  EXPECT_EQ(run_recorded(*p, 4).size(), 4u) << "the pool is usable after a throw";
}

TEST(SeedPool, DestroysIdleAndAfterRuns)
{
  for (int k = 0; k < 50; ++k) {
    auto p = pool(4);
    if (k % 2) run_recorded(*p, 7);
  }
  SUCCEED();
}

TEST(SeedPool, RunsNoJobs)
{
  auto p = pool(2);
  p->run({});
  EXPECT_EQ(run_recorded(*p, 1).size(), 1u);
}

TEST(SeedPool, RefusesNoWorkerOrNoSolver)
{
  EXPECT_THROW(mmd::SeedPool(0, mmd::make_dense_solver("daqp"), "daqp", mmd::DenseQpOptions{}), std::invalid_argument);
  EXPECT_THROW(mmd::SeedPool(2, nullptr, "daqp", mmd::DenseQpOptions{}), std::invalid_argument);
}
