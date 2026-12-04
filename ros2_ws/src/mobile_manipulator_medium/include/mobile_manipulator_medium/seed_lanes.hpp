#pragma once
// The campaigns' stand-in for the clock when F2 solves its seeds side by side (review plan item 2; design
// docs/superpowers/specs/2026-12-04-parallel-seed-bank-design.md, "The clock and its stand-in"). Each worker has a lane:
// a clock counting the SCP iterations its seeds spent this cycle. A seed may spend what its lane has left of the cycle's
// budget; a round starts every lane at the cycle's longest lane so far (the time the previous round took). It depends on
// the seeds' iteration counts only, never on thread timing; with one worker it is the shared budget of today's serial
// loop. Each lane is touched by its own worker during a round; begin_round between rounds.
#include <vector>

namespace mobile_manipulator_medium
{
class SeedLanes
{
public:
  // std::invalid_argument for workers < 1 or budget < 1.
  SeedLanes(int workers, int budget);
  // Every lane's clock set to elapsed().
  void begin_round();
  // The lane of a round's seed `index_in_round`: index_in_round % workers.
  int lane(int index_in_round) const;
  // What a seed starting now in `lane` may spend: budget minus that lane's clock, at least 0.
  int left(int lane) const;
  void spend(int lane, int iterations);
  // The longest lane's clock.
  int elapsed() const;

private:
  int budget_;
  std::vector<int> clock_;
};
}  // namespace mobile_manipulator_medium
