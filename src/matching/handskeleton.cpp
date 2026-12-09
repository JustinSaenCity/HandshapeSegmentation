#include "lib/anim/anim.h"
#include "lib/math/math.h"
#include "segmentation/segmentation.h"
#include "handshape.h"

#include "handskeleton.h"

using namespace handskel;
using namespace handshape;
using namespace anim;
using namespace math;
using namespace segmentation;

std::vector<int> wrapping_indices = {2, 5, 8, 11, 14}; // NOTE: Based on the handshape representation, all atan2 calcs.

// NOTE: Note the coordinate system, later fixed in the handshape representation function by minding the wrapping in angle differences.
HandFrame make_hand_frame(const Eigen::Vector3d& middle_metacarpal,
                          const Eigen::Vector3d& middle_proximal,
                          const Eigen::Vector3d& index_metacarpal,
                          const Eigen::Vector3d& pinky_metacarpal) 
{
    HandFrame f; 
    f.valid = false;

    Eigen::Vector3d z = middle_proximal - middle_metacarpal;
    if (z.norm() < 1e-8) return f;
    z.normalize();

    Eigen::Vector3d y = index_metacarpal - pinky_metacarpal;
    y -= y.dot(z) * z;
    if (y.norm() < 1e-8) return f;
    y.normalize();

    Eigen::Vector3d x = y.cross(z).normalized();

    f.R.col(0) = x; f.R.col(1) = y; f.R.col(2) = z;
    f.origin = middle_metacarpal;
    f.valid = true;

    return f;
}

HandSkeleton Handskel::get_average_handskeleton_from_segment(
        const std::vector<JointLocationTrack>& tracks, const Segment& segment,
        const json& bone_mapping, bool use_virtual_leaf_bones, double leaf_bone_distance, 
        bool take_middle_50_percent) 
{
    int segment_length = segment.end - segment.start + 1;
    int start_frame = take_middle_50_percent ? segment.start + segment_length / 4 : segment.start;
    int end_frame = take_middle_50_percent ? segment.end - segment_length / 4 : segment.end;

    struct Entry { const JointLocationTrack* track = nullptr; Eigen::Vector3d HandSkeleton::* member; const char* finger; const char* joint; };
    std::vector<Entry> entries = {
        {nullptr, &HandSkeleton::thumb_metacarpal, "thumb", "metacarpal"},
        {nullptr, &HandSkeleton::thumb_proximal,   "thumb", "proximal"},
        {nullptr, &HandSkeleton::thumb_distal,     "thumb", "distal"},
        {nullptr, &HandSkeleton::thumb_tip,        "thumb", "tip"},
        {nullptr, &HandSkeleton::index_metacarpal, "index", "metacarpal"},
        {nullptr, &HandSkeleton::index_proximal,   "index", "proximal"},
        {nullptr, &HandSkeleton::index_middle,     "index", "middle"},
        {nullptr, &HandSkeleton::index_distal,     "index", "distal"},
        {nullptr, &HandSkeleton::index_tip,        "index", "tip"},
        {nullptr, &HandSkeleton::middle_metacarpal,"middle", "metacarpal"},
        {nullptr, &HandSkeleton::middle_proximal,  "middle", "proximal"},
        {nullptr, &HandSkeleton::middle_middle,    "middle", "middle"},
        {nullptr, &HandSkeleton::middle_distal,    "middle", "distal"},
        {nullptr, &HandSkeleton::middle_tip,       "middle", "tip"},
        {nullptr, &HandSkeleton::ring_metacarpal,  "ring", "metacarpal"},
        {nullptr, &HandSkeleton::ring_proximal,    "ring", "proximal"},
        {nullptr, &HandSkeleton::ring_middle,      "ring", "middle"},
        {nullptr, &HandSkeleton::ring_distal,      "ring", "distal"},
        {nullptr, &HandSkeleton::ring_tip,         "ring", "tip"},
        {nullptr, &HandSkeleton::pinky_metacarpal, "pinky", "metacarpal"},
        {nullptr, &HandSkeleton::pinky_proximal,   "pinky", "proximal"},
        {nullptr, &HandSkeleton::pinky_middle,     "pinky", "middle"},
        {nullptr, &HandSkeleton::pinky_distal,     "pinky", "distal"},
        {nullptr, &HandSkeleton::pinky_tip,        "pinky", "tip"},
    };

    // Fill in the tracks for each entry
    for (auto& e : entries) {
        if (use_virtual_leaf_bones && std::string(e.joint) == "tip")
            continue;

        for (const auto& t : tracks)
            if (t.name == bone_mapping.at(e.finger).at(e.joint).get<std::string>())
                { e.track = &t; break; }
    }

    // Helper function to find the track based on the bone type
    auto track_of = [&](Eigen::Vector3d HandSkeleton::* m) -> const JointLocationTrack* {
        for (auto& e : entries) if (e.member == m) return e.track;
        return nullptr;
    };
    auto* t_mid_metacarpal = track_of(&HandSkeleton::middle_metacarpal);
    auto* t_mid_proximal = track_of(&HandSkeleton::middle_proximal);
    auto* t_idx_metacarpal = track_of(&HandSkeleton::index_metacarpal);
    auto* t_pnk_metacarpal = track_of(&HandSkeleton::pinky_metacarpal);

    // For each frame in the segment, make a handframe and add the transformed joint positions to the sum
    HandSkeleton avg;
    std::vector<Eigen::Vector3d> sum(entries.size(), Eigen::Vector3d::Zero());
    int used = 0;
    for (int t = start_frame; t <= end_frame; ++t) {  // Each frame
        HandFrame f = make_hand_frame(t_mid_metacarpal->locations[t], t_mid_proximal->locations[t],
                                      t_idx_metacarpal->locations[t], t_pnk_metacarpal->locations[t]);
        if (!f.valid) continue;

        for (size_t i = 0; i < entries.size(); ++i) {  // Each joint
            // If using virtual leaf bones, compute the tip based on the distal joints location, local rotation and the bone distance
            if (use_virtual_leaf_bones && std::string(entries[i].joint) == "tip") {
                const JointLocationTrack* distal_track = track_of(entries[i-1].member);
                const JointLocationTrack* pre_to_distal_track = track_of(entries[i-2].member);

                if (!distal_track || !pre_to_distal_track || distal_track->rotations.empty() || distal_track->locations.empty() || pre_to_distal_track->locations.empty()) {
                    printf("Warning: Missing data for virtual leaf bone computation for %s %s at frame %d\n", entries[i].finger, entries[i].joint, t);
                    continue;
                }

                Eigen::Quaterniond q_local(distal_track->rotations[t]);
                Eigen::Vector3d world_vector = distal_track->locations[t] - pre_to_distal_track->locations[t];
                Eigen::Vector3d tip_offset = q_local * (world_vector.normalized() * leaf_bone_distance);
                sum[i] += f.R.transpose() * ((distal_track->locations[t] + tip_offset) - f.origin);
            }
            else if (entries[i].track)
                sum[i] += f.R.transpose() * (entries[i].track->locations[t] - f.origin);
        }
        ++used;
    }
    if (used == 0) return avg;

    for (size_t i = 0; i < entries.size(); ++i)
        if (entries[i].track || (use_virtual_leaf_bones && std::string(entries[i].joint) == "tip"))
            avg.*(entries[i].member) = sum[i] / used;

    return avg;
}

std::vector<HandSkeleton> get_handskeletons_from_files(const std::vector<std::string>& handshape_files, const std::vector<std::string>& bones, const json& bone_mapping, bool use_virtual_leaf_bones, double leaf_bone_distance) {
    std::vector<HandSkeleton> handshapes;
    for (const auto& handshape_file : handshape_files) {
        double handshape_fps;
        std::vector<JointLocationTrack> handshape_location_tracks;
        Anim::get_location_tracks_from_fbx(handshape_file, bones, handshape_location_tracks, handshape_fps);
        if (handshape_location_tracks.empty()) continue;

        // Process the tracks
        HandSkeleton average_handshape = Handskel::get_average_handskeleton_from_segment(handshape_location_tracks, Segment{0, static_cast<int>(handshape_location_tracks[0].locations.size() - 1)}, bone_mapping, use_virtual_leaf_bones, leaf_bone_distance, true);
        handshapes.push_back(average_handshape);
    }
    return handshapes;
}

// --------------------------------

// double selection_distance(const std::vector<double>& shape1, const std::vector<double>& shape2) {
//     // Turn selection chance into 0, 0.5 or 1
//     std::vector<double> shape1_selection = shape1;
//     std::vector<double> shape2_selection = shape2;
//     for (double& val : shape1_selection) val = (val < 0.2) ? 0.0 : ((val < 0.8) ? 0.5 : 1.0);
//     for (double& val : shape2_selection) val = (val < 0.2) ? 0.0 : ((val < 0.8) ? 0.5 : 1.0);
    
//     // Distance between 0 and 1 is 1, between 0.5 and 1 or 0 is 0 and between both 1s and 0s is 0
//     double distance = 0.0;
//     for (size_t i = 0; i < shape1_selection.size(); ++i) {
//         double diff = std::abs(shape1_selection[i] - shape2_selection[i]);
//         if (diff < 1.0) distance += 0.0;  // Not complete opposites
//         else distance += 1.0;  // One is 0 and the other is 1
//     }
//     return distance;
// }

double selection_distance(const std::vector<double>& shape1,
                          const std::vector<double>& shape2) {
    assert(shape1.size() == shape2.size());

    const std::size_t n = shape1.size();
    const double* a = shape1.data();
    const double* b = shape2.data();

    double distance = 0.0;  // if 1 and 0, add 1, if both same, add 0 if 0.5 and 0 or 1, add 0.25
    for (std::size_t i = 0; i < n; ++i) {
        // double a_val = a[i] < 0.1 ? 0.0 : (a[i] < 0.9 ? 0.5 : 1.0);
        // double b_val = b[i] < 0.1 ? 0.0 : (b[i] < 0.9 ? 0.5 : 1.0);
        // double a_val = a[i] > 0.8 ? 1.0 : 0.0;
        // double b_val = b[i] > 0.8 ? 1.0 : 0.0;
        double a_val = a[i] > 0.6 ? 1.0 : 0.0;
        double b_val = b[i] > 0.6 ? 1.0 : 0.0;

        // if (a_val == b_val) {
        //     distance += 0.0;  // Both same
        // } else if ((a_val == 0.5 && (b_val == 0.0 || b_val == 1.0)) ||
        //            (b_val == 0.5 && (a_val == 0.0 || a_val == 1.0))) {
        //     distance += 0.25;  // One is 0.5 and the other is 0 or 1
        // } else {
        //     distance += 1.0;  // One is 0 and the other is 1
        // }
        double diff = std::abs(a_val - b_val);
        distance += diff;
    }
    return distance;
}

double handskeleton_distance(const HandSkeleton& shape1, const HandSkeleton& shape2, const MatchingMethod method, const SelectionParams& params) {
    std::vector<double> shape1_selection = Handshape::get_selection_features(shape1, params);
    std::vector<double> shape2_selection = Handshape::get_selection_features(shape2, params);
    return selection_distance(shape1_selection, shape2_selection);
    // return Math::get_euclidean_distance(shape1_selection, shape2_selection);
    std::vector<double> shape1_vec = Handshape::compute_handshape_representation(shape1);
    std::vector<double> shape2_vec = Handshape::compute_handshape_representation(shape2);

    switch (method) {
        case MatchingMethod::Euclidean:
            return Math::get_euclidean_distance(shape1_vec, shape2_vec, wrapping_indices);
        case MatchingMethod::Cosine:
            return 1.0 - Math::get_cosine_similarity(shape1_vec, shape2_vec, wrapping_indices);  // Convert similarity to distance
        case MatchingMethod::Manhattan:
            return Math::get_manhattan_distance(shape1_vec, shape2_vec, wrapping_indices);
        default:
            throw std::invalid_argument("Unknown matching method.");
    }
}

std::vector<Match> Handskel::match_handskeletons(const std::vector<HandSkeleton>& handskeletons, const HandSkeleton& input_handskeleton, const MatchingMethod method, const SelectionParams& params) {
    std::vector<Match> matches;
    for (size_t i = 0; i < handskeletons.size(); ++i) {
        double distance = handskeleton_distance(handskeletons[i], input_handskeleton, method, params);
        matches.push_back({static_cast<int>(i), distance});
    }

    // Sort matches by distance
    std::sort(matches.begin(), matches.end(), [](const Match& a, const Match& b) {
        return a.distance < b.distance;
    });

    return matches;
}

void create_distance_matrix_from_handskeletons(const std::vector<HandSkeletonInfo>& handshapes, const MatchingMethod method, const SelectionParams& params, std::string output_file)
{
    int N = handshapes.size();
    std::vector<std::vector<double>> distance_matrix(N, std::vector<double>(N, 0.0));

    for (int i = 0; i < N; ++i) {
        for (int j = i + 1; j < N; ++j) {
            double distance = handskeleton_distance(handshapes[i].handskeleton, handshapes[j].handskeleton, method, params);
            distance_matrix[i][j] = distance;
            distance_matrix[j][i] = distance; // Symmetric
        }
    }

    std::ofstream file(output_file);
    if (!file.is_open()) {
        throw std::runtime_error("Could not open output file: " + output_file);
    }

    // Write header
    file << "Name";
    for (const auto& handshape_info : handshapes) {
        file << "," << handshape_info.name;
    }

    file << "\n";

    // Write distance matrix
    for (int i = 0; i < N; ++i) {
        file << handshapes[i].name;  // Write the name of the handshape
        for (int j = 0; j < N; ++j) {
            file << "," << distance_matrix[i][j];
        }
        file << "\n";
    }

    file.close();
}

HandSkeletonInfo Handskel::get_handskeletoninfo_from_file(const std::string& handshape_file,
    const std::vector<std::string>& bones, const json& bone_mapping, bool use_virtual_leaf_bones,
    double leaf_bone_distance, const std::string& string_addition,
    const Segment& segment, bool take_middle_50_percent) 
{
    double handshape_fps;
    std::vector<JointLocationTrack> handshape_location_tracks;
    Anim::get_location_tracks_from_fbx(handshape_file, bones, handshape_location_tracks, handshape_fps);
    if (handshape_location_tracks.empty()) return {"", HandSkeleton()};

    // Handle the case where the segment end is -1, which means we want to use the entire track
    Segment effective_segment = segment;
    if (segment.end == -1) effective_segment.end = static_cast<int>(handshape_location_tracks[0].locations.size() - 1);

    // Process the tracks
    HandSkeleton average_handshape = Handskel::get_average_handskeleton_from_segment(handshape_location_tracks, effective_segment, bone_mapping, use_virtual_leaf_bones, leaf_bone_distance, take_middle_50_percent);
    std::string name = handshape_file.substr(handshape_file.find_last_of("/\\") + 1); // Extract filename from path
    if (!string_addition.empty()) name += "_" + string_addition;

    return {name, average_handshape};
}

void Handskel::create_distance_matrix_from_handshapefiles(const std::vector<std::string>& handshape_files, const std::vector<std::string>& input_files, const std::vector<std::string>& bones, const json& bone_mapping, const bool use_virtual_leaf_bones, const double leaf_bone_distance, const MatchingMethod method, const SelectionParams& params, const std::string& output_file) {
    std::vector<HandSkeletonInfo> handskeletons_info;

    for (const auto& handshape_file : handshape_files) {
        HandSkeletonInfo handskeleton_info = Handskel::get_handskeletoninfo_from_file(handshape_file, bones, bone_mapping, use_virtual_leaf_bones, leaf_bone_distance);
        if (!handskeleton_info.name.empty())
            handskeletons_info.push_back(handskeleton_info);
    }

    for (const auto& input_file : input_files) {
        double fps;
        std::vector<JointTrack> tracks;
        Anim::get_quaternion_tracks_from_fbx(input_file, {}, tracks, fps);
        if (tracks.empty()) continue;

        std::vector<SegmentData> segments = Segmentation::get_segments(tracks, fps, "./segmentation_config.json", true);

        for (int i = 0; i < segments.size(); ++i) {
            HandSkeletonInfo handskeleton_info = Handskel::get_handskeletoninfo_from_file(input_file, bones, bone_mapping, use_virtual_leaf_bones, leaf_bone_distance, std::to_string(i), segments[i].segment, true);
            if (!handskeleton_info.name.empty())
                handskeletons_info.push_back(handskeleton_info);
        }
    }

    create_distance_matrix_from_handskeletons(handskeletons_info, method, params, output_file);
}
