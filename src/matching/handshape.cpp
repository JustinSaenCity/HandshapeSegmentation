#include <vector>
#include <Eigen/Geometry>

#include "handshape.h"

using namespace handshape;

Eigen::Vector3d get_palm_center(const std::vector<Eigen::Vector3d>& metacarpal_joint_positions) {
    if (metacarpal_joint_positions.empty()) {
        return Eigen::Vector3d(0, 0, 0);
    }

    Eigen::Vector3d sum(0, 0, 0);
    for (const Eigen::Vector3d& pos : metacarpal_joint_positions) {
        sum = sum + pos;
    }

    return sum / static_cast<double>(metacarpal_joint_positions.size());
}

Eigen::Vector3d get_palm_normal(const Eigen::Vector3d& ring_metacarpal_start, const Eigen::Vector3d& ring_metacarpal_end, const Eigen::Vector3d& index_metacarpal_start, const Eigen::Vector3d& index_metacarpal_end) {
    const Eigen::Vector3d ring_vector = ring_metacarpal_end - ring_metacarpal_start;
    const Eigen::Vector3d index_vector = index_metacarpal_end - index_metacarpal_start;

    return ring_vector.cross(index_vector);
}

Eigen::Vector3d safe_normalise(const Eigen::Vector3d& vec) {
    double norm = vec.norm();
    return (norm > 1e-8) ? (vec / norm) : Eigen::Vector3d(0, 0, 0);
}

Eigen::Vector3d get_finger_representation(const Eigen::Vector3d& finger_tip, const Eigen::Vector3d& finger_direction, const Eigen::Vector3d& palm_center, const Eigen::Vector3d& palm_normal) {
    const Eigen::Vector3d u = safe_normalise(palm_normal);
    const Eigen::Vector3d n = safe_normalise(finger_direction);
    const Eigen::Vector3d d = safe_normalise(finger_tip - palm_center);

    const Eigen::Vector3d v = safe_normalise((d / d.norm()).cross(u));
    const Eigen::Vector3d w = u.cross(v);

    const double alpha = std::acos(std::clamp(v.dot(n), -1.0, 1.0));
    const double phi = std::acos(std::clamp(u.dot(d / d.norm()), -1.0, 1.0));
    const double theta = std::atan2(w.dot(n), u.dot(n));  // NOTE: ATAN2
    // const double theta = std::atan(w.dot(n) / u.dot(n));

    return Eigen::Vector3d(alpha, phi, theta);
}

// double get_finger_curl(const Eigen::Vector3d& finger_tip, const Eigen::Vector3d& finger_ditsal, const Eigen::Vector3d& finger_metacarpal, const Eigen::Vector3d& finger_proximal) {
//     const Eigen::Vector3d straight_dir = safe_normalise(finger_proximal - finger_metacarpal);
//     const Eigen::Vector3d finger_dir = safe_normalise(finger_tip - finger_ditsal);

//     return std::acos(std::clamp(straight_dir.dot(finger_dir), -1.0, 1.0));
// }

double get_base_curl(const Eigen::Vector3d& mc, const Eigen::Vector3d& prox, const Eigen::Vector3d& after_prox) {
    const Eigen::Vector3d straight_dir = safe_normalise(prox - mc);
    const Eigen::Vector3d base_dir = safe_normalise(after_prox - prox);

    return std::acos(std::clamp(straight_dir.dot(base_dir), -1.0, 1.0));
}

double get_non_base_curl(const bool is_thumb, const Eigen::Vector3d& prox, const Eigen::Vector3d& middle,
                         const Eigen::Vector3d& distal, const Eigen::Vector3d& tip) {
    if (is_thumb) {
        const Eigen::Vector3d base_dir = safe_normalise(distal - prox);
        const Eigen::Vector3d tip_dir = safe_normalise(tip - distal);

        return std::acos(std::clamp(base_dir.dot(tip_dir), -1.0, 1.0));
    } else {
        const Eigen::Vector3d base_dir = safe_normalise(middle - prox);
        const Eigen::Vector3d middle_dir = safe_normalise(distal - middle);
        const Eigen::Vector3d tip_dir = safe_normalise(tip - distal);

        const double middle_curl = std::acos(std::clamp(base_dir.dot(middle_dir), -1.0, 1.0));
        const double tip_curl = std::acos(std::clamp(middle_dir.dot(tip_dir), -1.0, 1.0));

        return middle_curl + tip_curl;
    }
}

double thumb_distance(const Eigen::Vector3d& thumb_tip, const Eigen::Vector3d& other_tip, double scale) {
    const double thumb_distance = (other_tip - thumb_tip).norm();

    return 2 * std::atan(thumb_distance / scale);
}

double get_spread(const Eigen::Vector3d& prox_1, const Eigen::Vector3d& middle_1, const Eigen::Vector3d& prox_2, const Eigen::Vector3d& middle_2, const Eigen::Vector3d& palm_normal) {
    const Eigen::Vector3d dir_1 = safe_normalise(middle_1 - prox_1);
    const Eigen::Vector3d dir_2 = safe_normalise(middle_2 - prox_2);

    const Eigen::Vector3d dir_1_proj = dir_1 - (dir_1.dot(palm_normal)) * palm_normal;
    const Eigen::Vector3d dir_2_proj = dir_2 - (dir_2.dot(palm_normal)) * palm_normal;

    return std::acos(std::clamp(dir_1_proj.dot(dir_2_proj), -1.0, 1.0));
}

// ###########################################################
// SELECTION
// ###########################################################
double tip_distance(const Eigen::Vector3d& tip, const Eigen::Vector3d& palm_center, const double scale) {
    return (tip - palm_center).norm() / scale;
}

double total_curl(const Eigen::Vector3d& mc, const Eigen::Vector3d& prox, const Eigen::Vector3d& mid, const Eigen::Vector3d& dist, const Eigen::Vector3d& tip) {
    double base_curl = get_base_curl(mc, prox, mid);
    double non_base_curl = get_non_base_curl(false, prox, mid, dist, tip);

    return base_curl + non_base_curl;
}

double normalise_openness(const double d_tip, const double d_closed, const double d_open) {
    double openness = (d_tip - d_closed) / (d_open - d_closed + 1e-8);
    return std::clamp(openness, -0.5, 1.5);
}

double sigmoid(const double x) {
    return 1.0 / (1.0 + std::exp(-x));
}

double get_selection_chance_from_openness(const double openness, const double opennness0 = 0.3, const double tau = 0.1) {
    return sigmoid((openness - opennness0) / tau);
}

double get_selection_chance_from_curl(const double curl, const double curl0 = 1.8, const double tau = 0.3) {
    return sigmoid((curl0 - curl) / tau);
}

double combine_chances(const double from_openness, const double from_curl) {
    // printf("from_openness=%.2f, from_curl=%.2f\n", from_openness, from_curl);

    double agreement = 1.0 - std::abs(from_openness - from_curl);
    double mean = (from_openness + from_curl) * 0.5;

    return 0.5 + (mean - 0.5) * agreement;
}

std::vector<double> get_selection_features(const HandSkeleton& skeleton, const std::vector<double> d_closed, const std::vector<double> d_open) {
    std::vector<double> features;

    Eigen::Vector3d palm_center = get_palm_center({
        skeleton.thumb_metacarpal,
        skeleton.thumb_proximal,
        skeleton.index_metacarpal,
        skeleton.index_proximal,
        skeleton.middle_metacarpal,
        skeleton.middle_proximal,
        skeleton.ring_metacarpal,
        skeleton.ring_proximal,
        skeleton.pinky_metacarpal,
        skeleton.pinky_proximal
    });

    double scale = (skeleton.middle_proximal - skeleton.middle_metacarpal).norm();

    double index_tip_distance = tip_distance(skeleton.index_tip, palm_center, scale);
    double middle_tip_distance = tip_distance(skeleton.middle_tip, palm_center, scale);
    double ring_tip_distance = tip_distance(skeleton.ring_tip, palm_center, scale);
    double pinky_tip_distance = tip_distance(skeleton.pinky_tip, palm_center, scale);

    // printf("Tip distances: index=%.2f, middle=%.2f, ring=%.2f, pinky=%.2f\n", index_tip_distance, middle_tip_distance, ring_tip_distance, pinky_tip_distance);

    double index_openness = normalise_openness(index_tip_distance, d_closed[0], d_open[0]);
    double middle_openness = normalise_openness(middle_tip_distance, d_closed[1], d_open[1]);
    double ring_openness = normalise_openness(ring_tip_distance, d_closed[2], d_open[2]);
    double pinky_openness = normalise_openness(pinky_tip_distance, d_closed[3], d_open[3]);

    // printf("Openness: index=%.2f, middle=%.2f, ring=%.2f, pinky=%.2f\n", index_openness, middle_openness, ring_openness, pinky_openness);

    double index_curl = get_non_base_curl(false, skeleton.index_proximal, skeleton.index_middle, skeleton.index_distal, skeleton.index_tip);
    double middle_curl = get_non_base_curl(false, skeleton.middle_proximal, skeleton.middle_middle, skeleton.middle_distal, skeleton.middle_tip);
    double ring_curl = get_non_base_curl(false, skeleton.ring_proximal, skeleton.ring_middle, skeleton.ring_distal, skeleton.ring_tip);
    double pinky_curl = get_non_base_curl(false, skeleton.pinky_proximal, skeleton.pinky_middle, skeleton.pinky_distal, skeleton.pinky_tip);

    // printf("Curl: index=%.2f, middle=%.2f, ring=%.2f, pinky=%.2f\n", index_curl, middle_curl, ring_curl, pinky_curl);

    double total_index_curl = total_curl(skeleton.index_metacarpal, skeleton.index_proximal, skeleton.index_middle, skeleton.index_distal, skeleton.index_tip);
    double total_middle_curl = total_curl(skeleton.middle_metacarpal, skeleton.middle_proximal, skeleton.middle_middle, skeleton.middle_distal, skeleton.middle_tip);
    double total_ring_curl = total_curl(skeleton.ring_metacarpal, skeleton.ring_proximal, skeleton.ring_middle, skeleton.ring_distal, skeleton.ring_tip);
    double total_pinky_curl = total_curl(skeleton.pinky_metacarpal, skeleton.pinky_proximal, skeleton.pinky_middle, skeleton.pinky_distal, skeleton.pinky_tip);

    // printf("Total Curl: index=%.2f, middle=%.2f, ring=%.2f, pinky=%.2f\n", total_index_curl, total_middle_curl, total_ring_curl, total_pinky_curl);

    double index_selection_chance = combine_chances(get_selection_chance_from_openness(index_openness), get_selection_chance_from_curl(total_index_curl));
    double middle_selection_chance = combine_chances(get_selection_chance_from_openness(middle_openness), get_selection_chance_from_curl(total_middle_curl));
    double ring_selection_chance = combine_chances(get_selection_chance_from_openness(ring_openness), get_selection_chance_from_curl(total_ring_curl));
    double pinky_selection_chance = combine_chances(get_selection_chance_from_openness(pinky_openness), get_selection_chance_from_curl(total_pinky_curl));

    features.push_back(index_selection_chance);
    features.push_back(middle_selection_chance);
    features.push_back(ring_selection_chance);
    features.push_back(pinky_selection_chance);
    
    return features;
}

#include <iostream>
#include "matching/handskeleton.h"
using namespace handskel;

void print_selection_of(const HandSkeleton& skeleton, const std::vector<double> d_closed, const std::vector<double> d_open) {
    const std::vector<double> features = get_selection_features(skeleton, d_closed, d_open);
    std::cout << "gemeten s: [";
    for (size_t i = 0; i < features.size(); ++i) {
        if (i > 0) std::cout << ", ";
        std::cout << std::round(features[i] * 100.0) / 100.0;
    }
    std::cout << "]" << std::endl;
}

void Handshape::print_selection_table() {
    std::vector<std::string> fbx_files = {
        "fbx/handshapes/palmer/RecordedMirrored/A.FBX",
        "fbx/handshapes/palmer/RecordedMirrored/S.FBX",
        "fbx/handshapes/palmer/RecordedMirrored/B.FBX",
        "fbx/handshapes/palmer/RecordedMirrored/5-1.FBX",
        "fbx/handshapes/palmer/RecordedMirrored/5_Claw.FBX",
        "fbx/handshapes/palmer/RecordedMirrored/B_Bent.FBX",
        "fbx/handshapes/palmer/RecordedMirrored/1-1.FBX",
        "fbx/handshapes/palmer/RecordedMirrored/V.FBX",
        "fbx/handshapes/palmer/RecordedMirrored/Y.FBX",
        "fbx/handshapes/palmer/RecordedMirrored/L.FBX",
    };

    std::string matching_config_file = "matching_config.json";
    MatchingConfig match_config = MatchingConfig::load_from_file(matching_config_file);

    for (const std::string& fbx_file : fbx_files) {
        HandSkeletonInfo handskeleton_info = Handskel::get_handskeletoninfo_from_file(
            fbx_file, {}, match_config.bone_mapping, match_config.use_virtual_leaf_bones, match_config.leaf_bone_distance);
        
        HandSkeleton skeleton = handskeleton_info.handskeleton;
        std::vector<double> d_closed = {1.3, 1.2, 1.0, 1.1};
        std::vector<double> d_open = {2.4, 2.6, 2.5, 2.1};

        printf("Handshape: %s\n", fbx_file.c_str());
        print_selection_of(skeleton, d_closed, d_open);
        std::cout << std::endl;
    }
}


struct Block { size_t start, size; double weight; };

const std::vector<Block> BLOCKS = {
    {0, 15, 1.0},   // paper
    {15, 10, 1.0},  // curl
    {25, 2, 1.0},   // thumb distance
    {27, 3, 1.0},   // spread
    {30, 4, 1.0},   // selection
};

std::vector<double> Handshape::compute_handshape_representation(const HandSkeleton& skeleton) {
    std::vector<Eigen::Vector3d> metacarpal_joint_positions = {
        skeleton.thumb_metacarpal,
        skeleton.thumb_proximal,
        skeleton.index_metacarpal,
        skeleton.index_proximal,
        skeleton.middle_metacarpal,
        skeleton.middle_proximal,
        skeleton.ring_metacarpal,
        skeleton.ring_proximal,
        skeleton.pinky_metacarpal,
        skeleton.pinky_proximal
    };

    Eigen::Vector3d palm_center = get_palm_center(metacarpal_joint_positions);

    Eigen::Vector3d palm_normal = get_palm_normal(skeleton.ring_metacarpal, skeleton.ring_proximal, skeleton.index_metacarpal, skeleton.index_proximal);

    std::vector<double> handshape_representation;

    std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> fingers = {
        {skeleton.thumb_tip, skeleton.thumb_tip - skeleton.thumb_distal},
        {skeleton.index_tip, skeleton.index_tip - skeleton.index_distal},
        {skeleton.middle_tip, skeleton.middle_tip - skeleton.middle_distal},
        {skeleton.ring_tip, skeleton.ring_tip - skeleton.ring_distal},
        {skeleton.pinky_tip, skeleton.pinky_tip - skeleton.pinky_distal}
    };

    for (const std::pair<Eigen::Vector3d, Eigen::Vector3d>& finger : fingers) {
        Eigen::Vector3d finger_representation = get_finger_representation(finger.first, finger.second, palm_center, palm_normal);
        handshape_representation.push_back(finger_representation.x());
        handshape_representation.push_back(finger_representation.y());
        handshape_representation.push_back(finger_representation.z());
    }

    // Curls
    std::vector<std::tuple<Eigen::Vector3d, Eigen::Vector3d, Eigen::Vector3d, Eigen::Vector3d, Eigen::Vector3d>> finger_curls = {
        {skeleton.thumb_tip, skeleton.thumb_distal, Eigen::Vector3d(), skeleton.thumb_proximal, skeleton.thumb_metacarpal},
        {skeleton.index_tip, skeleton.index_distal, skeleton.index_middle, skeleton.index_proximal, skeleton.index_metacarpal},
        {skeleton.middle_tip, skeleton.middle_distal, skeleton.middle_middle, skeleton.middle_proximal, skeleton.middle_metacarpal},
        {skeleton.ring_tip, skeleton.ring_distal, skeleton.ring_middle, skeleton.ring_proximal, skeleton.ring_metacarpal},
        {skeleton.pinky_tip, skeleton.pinky_distal, skeleton.pinky_middle, skeleton.pinky_proximal, skeleton.pinky_metacarpal}
    };

    // for (const std::tuple<Eigen::Vector3d, Eigen::Vector3d, Eigen::Vector3d, Eigen::Vector3d>& curl : finger_curls) {
    //     double curl_value = get_finger_curl(std::get<0>(curl), std::get<1>(curl), std::get<2>(curl), std::get<3>(curl));
    //     handshape_representation.push_back(curl_value);
    // }

    for (const std::tuple<Eigen::Vector3d, Eigen::Vector3d, Eigen::Vector3d, Eigen::Vector3d, Eigen::Vector3d>& curl : finger_curls) {
        bool is_thumb = (&curl == &finger_curls[0]);
        double base_curl_value = get_base_curl(std::get<4>(curl), std::get<3>(curl), std::get<2>(curl));
        double non_base_curl_value = get_non_base_curl(is_thumb, std::get<3>(curl), std::get<2>(curl), std::get<1>(curl), std::get<0>(curl));
        handshape_representation.push_back(base_curl_value);
        handshape_representation.push_back(non_base_curl_value);
    }

    // Thumb distance
    double scale = (skeleton.middle_proximal - skeleton.middle_metacarpal).norm();
    double thumb_index_dist = thumb_distance(skeleton.thumb_tip, skeleton.index_tip, scale);
    double thumb_middle_dist = thumb_distance(skeleton.thumb_tip, skeleton.middle_tip, scale);

    handshape_representation.push_back(thumb_index_dist);
    handshape_representation.push_back(thumb_middle_dist);

    // Spread
    std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> finger_pairs = {
        {skeleton.index_proximal, skeleton.index_middle},
        {skeleton.middle_proximal, skeleton.middle_middle},
        {skeleton.ring_proximal, skeleton.ring_middle},
        {skeleton.pinky_proximal, skeleton.pinky_middle}
    };

    for (size_t i = 0; i < finger_pairs.size() - 1; ++i) {
        double spread_value = get_spread(finger_pairs[i].first, finger_pairs[i].second,
                                         finger_pairs[i + 1].first, finger_pairs[i + 1].second,
                                         palm_normal);
        handshape_representation.push_back(spread_value);
    }

    // Selection features
    std::vector<double> d_closed = {1.3, 1.2, 1.0, 1.1};
    std::vector<double> d_open = {2.4, 2.6, 2.5, 2.1};
    std::vector<double> selection_features = get_selection_features(skeleton, d_closed, d_open);
    // Put them in a similar range as the acos and atan2 values (0 to pi), so multiply by pi
    for (double& feature : selection_features) {
        feature *= 3.14159265358979323846;  // TODO: Import for M_PI
    }
    handshape_representation.insert(handshape_representation.end(), selection_features.begin(), selection_features.end());

    // Apply weights
    for (const Block& block : BLOCKS) {
        for (size_t i = block.start; i < block.start + block.size && i < handshape_representation.size(); ++i) {
            handshape_representation[i] *= block.weight;
        }
    }

    return handshape_representation;
}

