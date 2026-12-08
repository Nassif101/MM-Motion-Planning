#pragma once
// Worker tracks and the moving/static split (perception plan Task 8, with Amendment 1's rules). Per scan the
// unexplained returns in the tracker's height band are clustered in the horizontal plane; a cluster of a worker's size
// is a detection, anything else (a wall, a pallet, a beam) stays static evidence for the voxel layer. A detection that
// moves becomes a track ("track/<id>") whose points never enter the layer, also when it stops later; one that has not
// moved by confirm_s becomes static evidence and keeps the confirmation its scans accumulated; when it walks off later,
// the track born of it hands the spot back to the layer (checkpoint 3). A track without detections coasts and ends
// when its space is seen free. Deterministic: the result depends only on the scans given.
#include <limits>
#include <string>
#include <vector>

#include "mobile_manipulator_perception/types.hpp"
#include "mobile_manipulator_perception/voxel_layer.hpp"

namespace mobile_manipulator_perception
{
// A candidate that turned out static: this scan's returns of it and its detections before this scan, for the voxel
// layer to credit (VoxelLayer::credit) so it keeps the confirmation they accumulated.
struct StaticCredit
{
  ScanPoints points;
  double since = 0.0;  // its first detection
  double last = 0.0;   // its detection before this scan
  int hits = 0;        // its detections before this scan
};

// Checkpoint 3 (the user 2026-12-06): where a worker stood still (static evidence, credited to the layer) before it
// walked off. Nothing may look through the spot again, so the layer forgets its voxels not hit since
// (VoxelLayer::release) when the track born of the worker appears.
struct WalkedOff
{
  Eigen::Vector3d lo, hi;  // the spot: its footprint square and its returns' box, grown by 0.1 m (z: its returns')
  double began = 0.0;      // the worker's first detection there (voxels confirmed before it are not its)
  double since = 0.0;      // the last scan a detection was seen on it
};

struct TrackerResult
{
  std::vector<Track> tracks;             // confirmed tracks, coasting included, by name
  std::vector<std::string> ended;        // tracks removed this scan
  std::vector<bool> static_points;       // per unexplained return: it may enter the voxel layer
  std::vector<StaticCredit> turned_static;  // candidates that turned out static this scan
  std::vector<WalkedOff> walked_off;        // spots handed back this scan by tracks of workers that stood still there
  // phase 5C Task 2 (G7): the stood records with someone on the spot (within half a footprint of its centre) within
  // track_coast_s and that no candidate or track has stepped off (hidden for a moment, it stays; walked off, it goes)
  std::vector<StandingDetection> standing;
};

class Tracker
{
public:
  explicit Tracker(const PerceptionConfig & config);
  // One scan's unexplained returns (after the self-filter and the map subtraction), at the scan's end time t; `layer`
  // (optional): the voxel layer before this scan, whose confirmed voxels make a detection on them static evidence;
  // `clearing` (optional): every return of the scan after the self-filter, whose rays through a track's box end it.
  // std::invalid_argument when t is not later than the previous scan's.
  TrackerResult update(const ScanPoints & unexplained, double t, const VoxelLayer * layer = nullptr,
                       const ScanPoints * clearing = nullptr);
  void reset();

private:
  struct Detection
  {
    double t = 0.0;                 // its returns' mean time
    double top = 0.0;               // its highest return
    Eigen::Vector3d center, size;   // the worker's footprint square
    Eigen::Vector3d box_offset, box_size;  // the box handed out: the square and every return (offset from `center`)
    Eigen::Vector2d left, right;    // its outermost returns across the sensor's ray (the silhouette's edges)
    std::vector<std::size_t> points;  // indices into the scan's unexplained returns
  };
  struct Sample
  {
    double t;
    Eigen::Vector3d center;
    Eigen::Vector2d left, right;
  };
  // A least-squares line through positions over time: its velocity and the positions' RMS distance from it.
  struct Fit
  {
    Eigen::Vector2d velocity = Eigen::Vector2d::Zero();
    double rms = 0.0;
  };
  struct Object  // a candidate or a confirmed track
  {
    int id = 0;
    bool confirmed = false;
    Eigen::Vector3d center, size, velocity = Eigen::Vector3d::Zero();
    Eigen::Vector3d box_offset = Eigen::Vector3d::Zero(), box_size = Eigen::Vector3d::Zero();  // the box handed out
    double first_seen = 0.0, last_seen = 0.0;  // its first and last detections' times
    int missed = 0;     // scans running without a detection
    bool seen = false;  // detected in the last scan
    int scans = 0;        // detections associated
    int still_scans = 0;  // consecutive detections fitted below track_still_speed_mps
    std::vector<Sample> history;  // within track_velocity_window_s
    double top = 0.0;     // the highest return of its detections (the whole-branch review's I3: a seen-free core's top)
    int free_scans = 0;   // scans running in which its space was seen free
    // checkpoint 3: the spot a worker stood on that it stepped off (0: none), and that spot; release_pending: born a
    // track, the spot to be handed back once no track hides it (the Task 9 review's I2)
    int from = 0;
    double from_since = 0.0, from_began = 0.0;
    Eigen::Vector3d from_lo = Eigen::Vector3d::Zero(), from_hi = Eigen::Vector3d::Zero();
    bool release_pending = false;
  };
  struct Static  // a candidate that turned out static: detections overlapping it are static evidence
  {
    Eigen::Vector3d center, size;
    double last_seen = 0.0;
    int id = 0;
    bool stood = false;  // a worker-sized detection that stood still for confirm_s (not a lost candidate's returns)
    Eigen::Vector3d lo = Eigen::Vector3d::Zero(), hi = Eigen::Vector3d::Zero();  // the spot (WalkedOff)
    double began = 0.0;  // the stood candidate's first detection
    // the Task 9 review's I2: the last scan a detection overlapping it lay within kStepOffM of its centre (its occupant
    // on the spot), and the centre of the farthest detection overlapping it in the last scan it was seen
    double held = 0.0;
    Eigen::Vector2d last_at = Eigen::Vector2d::Zero();
    // the whole-branch review's I2: the first offset from its centre a detection overlapping it showed after its occupant
    // was last held there (someone stepping off shows a small one; someone passing by enters at its edge)
    double first_off = std::numeric_limits<double>::infinity();
    // phase 5C Task 2 (its review's I1): the last scan a detection overlapping it lay within half a footprint of its
    // centre (someone standing on the spot, also after a small step or a partial first view). The standing export's
    // clock; `held` (0.1 m) stays the walk-off's.
    double occupied = 0.0;
  };
  std::vector<Detection> detect(const ScanPoints & unexplained) const;
  Eigen::Vector3d predicted(const Object & object, double t) const;
  // no unexplained return lies inside the track's box at t, and at least track_free_rays rays of `clearing` cross the
  // box's core and end beyond the box
  bool seen_free(const Object & object, double t, const ScanPoints & unexplained, const ScanPoints & clearing) const;
  // a confirmed track's box lies between `sensor` and a sample of the spot [lo, hi] (its centre and corners)
  bool shadowed(const Eigen::Vector3d & lo, const Eigen::Vector3d & hi, const Eigen::Vector3d & sensor, double t) const;
  // The line through a part of the object's history (`part`: the centre, or an edge).
  template <class Part>
  static Fit fit(const std::vector<Sample> & history, Part part);
  PerceptionConfig config_;
  std::vector<Object> objects_;  // by id
  std::vector<Static> statics_;
  int next_id_ = 1, next_static_id_ = 1;
  double last_t_ = 0.0;
  bool any_ = false;
};
}  // namespace mobile_manipulator_perception
