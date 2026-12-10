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

struct FingerMeasurements {
    std::array<double, 4> tip_distance;  // index, middle, ring, pinky (genormaliseerd met scale)
    std::array<double, 4> total_curl;
};

FingerMeasurements measure_fingers(const HandSkeleton& s) {
    const Eigen::Vector3d palm_center = get_palm_center({
        s.thumb_metacarpal, s.thumb_proximal,
        s.index_metacarpal, s.index_proximal,
        s.middle_metacarpal, s.middle_proximal,
        s.ring_metacarpal, s.ring_proximal,
        s.pinky_metacarpal, s.pinky_proximal
    });
    const double scale = (s.middle_proximal - s.middle_metacarpal).norm();

    FingerMeasurements m;
    m.tip_distance = {
        tip_distance(s.index_tip,  palm_center, scale),
        tip_distance(s.middle_tip, palm_center, scale),
        tip_distance(s.ring_tip,   palm_center, scale),
        tip_distance(s.pinky_tip,  palm_center, scale)
    };
    m.total_curl = {
        total_curl(s.index_metacarpal,  s.index_proximal,  s.index_middle,  s.index_distal,  s.index_tip),
        total_curl(s.middle_metacarpal, s.middle_proximal, s.middle_middle, s.middle_distal, s.middle_tip),
        total_curl(s.ring_metacarpal,   s.ring_proximal,   s.ring_middle,   s.ring_distal,   s.ring_tip),
        total_curl(s.pinky_metacarpal,  s.pinky_proximal,  s.pinky_middle,  s.pinky_distal,  s.pinky_tip)
    };
    return m;
}

SelectionParams Handshape::calibrate_selection_params(const HandSkeleton& closed_hand,
                                           const HandSkeleton& open_hand,
                                           double confidence) {
    SelectionParams p;
    const FingerMeasurements c = measure_fingers(closed_hand);
    const FingerMeasurements o = measure_fingers(open_hand);

    const double logit = std::log(confidence / (1.0 - confidence));
    double curl_half_range_sum = 0.0;

    for (size_t i = 0; i < 4; ++i) {
        // Only use if open and close tip distance differ
        if (o.tip_distance[i] - c.tip_distance[i] > 1e-3) {
            p.d_closed[i] = c.tip_distance[i];
            p.d_open[i]   = o.tip_distance[i];
        }

        // Closed has high curl, open has low curl
        p.curl0[i] = 0.5 * (c.total_curl[i] + o.total_curl[i]);
        curl_half_range_sum += 0.5 * std::abs(c.total_curl[i] - o.total_curl[i]);
    }

    // Set threshold and tau based on confidence
    p.openness0 = 0.5;
    p.tau_openness = 0.5 / logit;

    const double mean_half_range = curl_half_range_sum / 4.0;
    if (mean_half_range > 1e-3) p.tau_curl = mean_half_range / logit;

    return p;
}

std::vector<double> Handshape::get_selection_features(const HandSkeleton& skeleton, const SelectionParams& params) {
    const FingerMeasurements m = measure_fingers(skeleton);
    std::vector<double> features(4);
    for (size_t i = 0; i < 4; ++i) {
        const double openness = normalise_openness(m.tip_distance[i], params.d_closed[i], params.d_open[i]);
        const double from_openness = get_selection_chance_from_openness(openness, params.openness0, params.tau_openness);
        const double from_curl = get_selection_chance_from_curl(m.total_curl[i], params.curl0[i], params.tau_curl);
        features[i] = combine_chances(from_openness, from_curl);
    }
    return features;
}

#include <iostream>
#include "matching/handskeleton.h"
using namespace handskel;

void print_selection_of(const HandSkeleton& skeleton, const SelectionParams& params) {
    const std::vector<double> features = Handshape::get_selection_features(skeleton, params);
    std::cout << "gemeten s: [";
    for (size_t i = 0; i < features.size(); ++i) {
        if (i > 0) std::cout << ", ";
        std::cout << std::round(features[i] * 100.0) / 100.0;
    }
    std::cout << "]" << std::endl;
}

void Handshape::print_selection_table(const SelectionParams& params) {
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

        printf("Handshape: %s\n", fbx_file.c_str());
        print_selection_of(skeleton, params);
        std::cout << std::endl;
    }
}


struct Block { size_t start, size;};

const std::vector<Block> BLOCKS = {
    {0, 15},   // paper
    {15, 10},  // curl
    {25, 2},   // thumb distance
    {27, 3},   // spread
    {30, 4},   // selection
};

std::vector<double> Handshape::compute_handshape_representation(const HandSkeleton& skeleton, const std::vector<double>& weights) {
    printf("Computing handshape representation for skeleton:\n");
    printf("Weights: ");
    for (double w : weights) printf("%f ", w);
    printf("\n");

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
    SelectionParams params;  // Use default parameters for selection features
    std::vector<double> selection_features = Handshape::get_selection_features(skeleton, params);
    // Put them in a similar range as the acos and atan2 values (0 to pi), so multiply by pi
    for (double& feature : selection_features) {
        feature *= 3.14159265358979323846;  // TODO: Import for M_PI
    }
    handshape_representation.insert(handshape_representation.end(), selection_features.begin(), selection_features.end());

    // Apply weights
    // for (const Block& block : BLOCKS) {
    for (size_t b = 0; b < BLOCKS.size(); ++b) {
        const Block& block = BLOCKS[b];
        for (size_t i = block.start; i < block.start + block.size && i < handshape_representation.size(); ++i) {
            printf("Before weighting: handshape_representation[%zu] = %f, weight = %f\n", i, handshape_representation[i], weights[b]);
            printf("After weighting: handshape_representation[%zu] = %f\n", i, handshape_representation[i] * weights[b]);
            handshape_representation[i] *= weights[b];
        }
    }

    return handshape_representation;
}

