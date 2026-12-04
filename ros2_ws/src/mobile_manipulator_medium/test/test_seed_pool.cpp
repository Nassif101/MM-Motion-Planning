// The worker pool for F2's seeds side by side (review plan item 2; design
// docs/superpowers/specs/2026-12-04-parallel-seed-bank-design.md, "Workers").
#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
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
  const std::set<const mmd::DenseQpSolver *> distinct{solvers.at(0), solvers.at(1), solvers.at(2)};
  EXPECT_EQ(distinct.size(), 3u) << "Task 2 review M2: every worker its own solver";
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

TEST(SeedPool, RethrowsByIndexNotByTime)
{
  // Task 2 review I1: job 2 (worker 0) throws first; job 1 (worker 1) throws after it: the lowest index wins
  auto p = pool(2);
  std::atomic<bool> two_threw{false};
  std::vector<Job> js;
  js.push_back([](mmd::DenseQpSolver &, int) {});
  js.push_back([&](mmd::DenseQpSolver &, int) {
    const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!two_threw.load() && std::chrono::steady_clock::now() < until) std::this_thread::yield();
    throw std::runtime_error("one");
  });
  js.push_back([&](mmd::DenseQpSolver &, int) {
    two_threw.store(true);
    throw std::runtime_error("two");
  });
  try {
    p->run(js);
    FAIL() << "no exception";
  } catch (const std::runtime_error & e) {
    EXPECT_STREQ(e.what(), "one");
  }
  EXPECT_TRUE(two_threw.load());
}

TEST(SeedPool, ManyBackToBackRuns)
{
  // Task 2 review M3: the hand-over between runs, 5,000 times
  auto p = pool(4);
  std::atomic<int> sum{0};
  for (int k = 0; k < 5000; ++k) {
    std::vector<Job> js;
    for (int i = 0; i < 1 + k % 6; ++i) js.push_back([&](mmd::DenseQpSolver &, int) { ++sum; });
    p->run(js);
  }
  int expected = 0;
  for (int k = 0; k < 5000; ++k) expected += 1 + k % 6;
  EXPECT_EQ(sum.load(), expected);
}

TEST(SeedPool, WorkersSolveTheSameQpTheSame)
{
  // Task 2 review M3: every worker's DAQP solves a small QP to the same result (a direct check for the thread run)
  mmd::DenseQp qp;
  qp.H = Eigen::MatrixXd::Identity(3, 3) * 2.0;
  qp.g = Eigen::Vector3d(-2.0, 1.0, -0.5);
  qp.A = Eigen::MatrixXd::Ones(1, 3);
  qp.lA = Eigen::VectorXd::Constant(1, -1.0);
  qp.uA = Eigen::VectorXd::Constant(1, 0.5);
  qp.lb = Eigen::VectorXd::Constant(3, -1.0);
  qp.ub = Eigen::VectorXd::Constant(3, 1.0);
  auto p = pool(4);
  std::vector<Eigen::VectorXd> x(16);
  std::vector<char> ok(16, 0);
  std::vector<Job> js;
  for (int i = 0; i < 16; ++i)
    js.push_back([&, i](mmd::DenseQpSolver & solver, int) {
      const auto r = solver.solve(qp, nullptr);
      ok[i] = r.ok;
      x[i] = r.x;
    });
  p->run(js);
  for (int i = 0; i < 16; ++i) {
    EXPECT_TRUE(ok[i]) << i;
    EXPECT_TRUE(x[i] == x[0]) << i;
  }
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

TEST(SeedPool, RefusesSeveralWorkersWithAnotherBackend)
{
  // Task 2 review M5: a result independent of its worker's history holds for DAQP only
  EXPECT_THROW(mmd::SeedPool(2, mmd::make_dense_solver("osqp"), "osqp", mmd::DenseQpOptions{}), std::invalid_argument);
  EXPECT_NO_THROW(mmd::SeedPool(1, mmd::make_dense_solver("osqp"), "osqp", mmd::DenseQpOptions{}));
}
