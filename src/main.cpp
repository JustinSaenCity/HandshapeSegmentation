#include <ufbx.h>
#include <Eigen/Geometry>

#include <cstdio>
#include <string>
#include <vector>

#include "lib/types.h"
#include <filesystem>
#include <fstream>
#include <algorithm>
#include <chrono>

#include "lib/math/math.h"
#include "lib/anim/anim.h"
#include "lib/config/matching_config.h"
#include "lib/normalisation/canonhand.h"
#include "matching/handskeleton.h"
#include "matching/handshape.h"
#include "segmentation/segmentation.h"

using namespace math;
using namespace anim;
using namespace segmentation;
using namespace handskel;
using namespace handshape;

std::vector<SegmentData> segment(std::string fbx_file, std::string segmentation_config_file, std::string matching_config_file)
{
    MatchingConfig match_config = MatchingConfig::load_from_file(matching_config_file);

    // Get the quaternion tracks from the FBX file
    double fps;
    std::vector<JointTrack> tracks;
    Anim::get_quaternion_tracks_from_fbx(fbx_file, {}, tracks, fps);

    // Get pre-match info, to set if we want to get the data for matching from the segmentation
    PreMatchInfo pre_match_info = PreMatchInfo();
    pre_match_info.do_pre = true;
    pre_match_info.bone_mapping = match_config.bone_mapping;
    pre_match_info.use_virtual_leaf_bones = match_config.use_virtual_leaf_bones;
    pre_match_info.leaf_bone_distance = match_config.leaf_bone_distance;
    pre_match_info.hand_location_tracks.clear();
    Anim::get_location_tracks_from_fbx(fbx_file, {}, pre_match_info.hand_location_tracks, fps);

    // Get the segments from the joint tracks
    std::vector<SegmentData> segments = Segmentation::get_segments(
        tracks, fps, segmentation_config_file, true, true, pre_match_info);

    printf("Segmentation complete. Results saved to output/\n");

    return segments;
}

// Struct for not loading the same things multiple times
struct Library {
    std::vector<std::string> files;
    std::vector<HandSkeleton> skeletons;
    SelectionParams params;
};

Library load_library(const MatchingConfig& cfg)
{
    Library lib;
    lib.files = Anim::get_all_handshape_files(cfg.handshape_dir);
    lib.skeletons.reserve(lib.files.size());
    for (const std::string& f : lib.files) {
        HandSkeletonInfo info = Handskel::get_handskeletoninfo_from_file(
            f, {}, cfg.bone_mapping, cfg.use_virtual_leaf_bones, cfg.leaf_bone_distance);
        lib.skeletons.push_back(info.handskeleton);
    }

    HandSkeleton closed_hand = Handskel::get_handskeletoninfo_from_file(
        cfg.closed_hand_file, {}, cfg.bone_mapping, cfg.use_virtual_leaf_bones, cfg.leaf_bone_distance).handskeleton;
    HandSkeleton open_hand = Handskel::get_handskeletoninfo_from_file(
        cfg.open_hand_file, {}, cfg.bone_mapping, cfg.use_virtual_leaf_bones, cfg.leaf_bone_distance).handskeleton;
    lib.params = Handshape::calibrate_selection_params(closed_hand, open_hand);

    return lib;
}

void match(std::string matching_config_file, const std::vector<SegmentData>& segments, int segment_index, const std::vector<double>& weights, const int k = 10, bool canonicalise = false)
{
    MatchingConfig match_config = MatchingConfig::load_from_file(matching_config_file);
    Library lib = load_library(match_config);

    // Get handshape files from the handshapes folder
    std::vector<std::string> handshape_files = Anim::get_all_handshape_files(match_config.handshape_dir);

    // Get all HandSkeletons from the handshape files
    std::vector<HandSkeleton> handshape_handskeletons;
    for (const std::string& handshape_file : handshape_files) {
        HandSkeletonInfo handskeleton_info = Handskel::get_handskeletoninfo_from_file(
            handshape_file, {}, match_config.bone_mapping, match_config.use_virtual_leaf_bones, match_config.leaf_bone_distance);
        
        handshape_handskeletons.push_back(handskeleton_info.handskeleton);
    }

    HandSkeleton target_skeleton = segments[segment_index].hand_skeleton;

    // Canonicalise the hand skeleton if requested
    if (canonicalise) {
        for (auto& handskeleton : handshape_handskeletons) {
            auto canonicalised = hand_canon::canonicalise(handskeleton, target_skeleton);
            if (canonicalised) {
                handskeleton = *canonicalised;
            }
        }

        // NOTE: At this point the following does nothing. But it is here in case we want to reference a different skeleton.
        // auto canonicalised_segment = hand_canon::canonicalise(target_skeleton, target_skeleton);
        // if (canonicalised_segment) {
        //     target_skeleton = *canonicalised_segment;
        // }
    }

    // Match
    std::vector<Match> matches = Handskel::match_handskeletons(
        handshape_handskeletons, target_skeleton, match_config.matching_method, lib.params, weights);

    printf("Matches for segment %d:\n", segment_index);
    int i = 0;
    for (const Match& match : matches) {
        printf("Handshape ID: %d, File: %s \t Distance: %f\n",
            match.handshape_id, handshape_files[match.handshape_id].c_str(), match.distance);
        if (++i >= k) break;  // Limit to top k matches
    }

    // Write matches to handshape_matches.csv
    std::filesystem::create_directory("output");
    std::ofstream csv_file("output/handshape_matches.csv");
    csv_file << "rank,handshape_file,distance\n";
    for (int i = 0; i < static_cast<int>(matches.size()); ++i) {
        const Match& match = matches[i];
        csv_file << (i + 1) << "," << handshape_files[match.handshape_id] << "," << match.distance << "\n";
    }
    csv_file.close();

    printf("Matching complete. Results saved to output/handshape_matches.csv\n");
}

std::vector<Match> match_segment(const MatchingConfig& cfg, const Library& lib,
                                 const HandSkeleton& target, bool canonicalise,
                                 const std::vector<double>& weights)
{
    if (!canonicalise)
        return Handskel::match_handskeletons(lib.skeletons, target, cfg.matching_method, lib.params, weights);

    // Canonicalise
    std::vector<HandSkeleton> canon = lib.skeletons;
    for (auto& hs : canon) {
        if (auto c = hand_canon::canonicalise(hs, target)) hs = *c;
    }
    return Handskel::match_handskeletons(canon, target, cfg.matching_method, lib.params, weights);
}

void match_all(const std::string& fbx_file, bool canonicalise, const std::vector<double>& weights)
{
    MatchingConfig cfg = MatchingConfig::load_from_file("matching_config.json");
    std::vector<SegmentData> segments =
        segment(fbx_file, "segmentation_config.json", "matching_config.json");
    Library lib = load_library(cfg);

    std::filesystem::create_directory("output");
    std::ofstream csv("output/handshape_matches_all.csv");
    csv << "segment,rank,handshape_file,distance\n";

    for (int s = 0; s < static_cast<int>(segments.size()); ++s) {
        std::vector<Match> matches =
            match_segment(cfg, lib, segments[s].hand_skeleton, canonicalise, weights);
        for (int r = 0; r < static_cast<int>(matches.size()); ++r) {
            csv << s << "," << (r + 1) << "," << lib.files[matches[r].handshape_id]
                << "," << matches[r].distance << "\n";
        }
    }
    printf("Matched %zu segments. Results saved to output/handshape_matches_all.csv\n",
           segments.size());
}

static std::string trim(const std::string& s)
{
    const char* ws = " \t\r\n";
    size_t b = s.find_first_not_of(ws);
    if (b == std::string::npos) return "";
    size_t e = s.find_last_not_of(ws);
    return s.substr(b, e - b + 1);
}

void match_batch(const std::string& list_file, bool canonicalise, const std::vector<double>& weights)
{
    // Read the list of FBX files from the provided text file
    std::vector<std::string> fbx_paths;
    {
        std::ifstream in(list_file);
        if (!in) { printf("Cannot open list file: %s\n", list_file.c_str()); return; }
        std::string line;
        while (std::getline(in, line)) {
            line = trim(line);
            if (!line.empty() && line[0] != '#') fbx_paths.push_back(line);
        }
    }

    // Load the settings and handshapes once
    MatchingConfig cfg = MatchingConfig::load_from_file("matching_config.json");
    Library lib = load_library(cfg);
    printf("Library loaded: %zu handshapes. Processing %zu animations.\n",
           lib.skeletons.size(), fbx_paths.size());

    std::filesystem::create_directory("output");
    std::ofstream matches_csv("output/batch_matches.csv");
    std::ofstream segments_csv("output/batch_segments.csv");
    matches_csv << "fbx_file,segment,rank,handshape_file,distance\n";
    bool segments_header_written = false;

    for (size_t n = 0; n < fbx_paths.size(); ++n) {
        const std::string& path = fbx_paths[n];
        std::string name = std::filesystem::path(path).filename().string();
        auto t0 = std::chrono::steady_clock::now();

        try {
            std::vector<SegmentData> segments =
                segment(path, "segmentation_config.json", "matching_config.json");

            // Get data from the segmentation outputs
            {
                std::ifstream seg_in("output/handshape_segments.csv");
                std::string header;
                std::getline(seg_in, header);
                header = trim(header);
                if (!segments_header_written) {
                    segments_csv << "fbx_file," << header << "\n";
                    segments_header_written = true;
                }
                std::string line;
                while (std::getline(seg_in, line)) {
                    line = trim(line);
                    if (!line.empty()) segments_csv << name << "," << line << "\n";
                }
            }

            for (int s = 0; s < static_cast<int>(segments.size()); ++s) {
                std::vector<Match> matches =
                    match_segment(cfg, lib, segments[s].hand_skeleton, canonicalise, weights);
                for (int r = 0; r < static_cast<int>(matches.size()); ++r) {
                    matches_csv << name << "," << s << "," << (r + 1) << ","
                                << lib.files[matches[r].handshape_id] << ","
                                << matches[r].distance << "\n";
                }
            }

            double secs = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - t0).count();
            fprintf(stderr, "[%zu/%zu] %s: %zu segments (%.1fs)\n",
                    n + 1, fbx_paths.size(), name.c_str(), segments.size(), secs);
        }
        catch (const std::exception& e) {
            fprintf(stderr, "[%zu/%zu] %s FAILED: %s\n",
                    n + 1, fbx_paths.size(), name.c_str(), e.what());
        }

        matches_csv.flush();
        segments_csv.flush();
    }
    printf("Batch complete. See output/batch_matches.csv and output/batch_segments.csv\n");
}

static std::string pattern_to_string(int pattern, size_t n_fingers = 4) {
    std::string s = "[";
    for (size_t i = 0; i < n_fingers; ++i) {
        if (i > 0) s += ",";
        s += ((pattern >> i) & 1) ? "1" : "0";
    }
    s += "]";
    return s;
}

static std::string stem_of(const std::string& path) {
    return std::filesystem::path(path).stem().string();
}

void class_size()
{
    MatchingConfig cfg = MatchingConfig::load_from_file("matching_config.json");
    Library lib = load_library(cfg);

    std::map<int, std::vector<std::string>> by_pattern;
    for (size_t k = 0; k < lib.skeletons.size(); ++k) {
        auto f = Handshape::get_selection_features(lib.skeletons[k], lib.params);
        int pattern = 0;
        for (size_t i = 0; i < f.size(); ++i) pattern |= (f[i] > 0.6) << i;
        by_pattern[pattern].push_back(stem_of(lib.files[k]));
    }

    printf("Pattern legend: [index,middle,ring,pinky], 1 = selected\n\n");
    for (const auto& [pattern, names] : by_pattern) {
        printf("Pattern %2d %s (%zu):", pattern, pattern_to_string(pattern).c_str(), names.size());
        for (const auto& n : names) printf(" %s", n.c_str());
        printf("\n");
    }
}

void dist_mat(std::string matching_config_file)
{
    MatchingConfig match_config = MatchingConfig::load_from_file(matching_config_file);
    Library lib = load_library(match_config);

    // Get all fbx files from the fbx folder
    std::vector<std::string> fbx_files;
    std::string fbx_dir = "fbx";
    for (const auto& entry : std::filesystem::directory_iterator(fbx_dir)) {
        if (entry.is_regular_file() &&
        (entry.path().extension().string() == ".fbx" || entry.path().extension().string() == ".FBX")) {
            fbx_files.push_back(entry.path().string());
        }
    }

    // Get handshape files from the handshapes folder
    std::vector<std::string> handshape_files = Anim::get_all_handshape_files(match_config.handshape_dir);

    // Create distance matrix from handshape files and fbx files
    std::vector<double> weights = {1.0, 1.0, 1.0, 1.0, 1.0};
    Handskel::create_distance_matrix_from_handshapefiles(
        handshape_files, fbx_files, {}, match_config.bone_mapping,
        match_config.use_virtual_leaf_bones, match_config.leaf_bone_distance,
        match_config.matching_method, lib.params, weights, "output/handshape_distance_matrix_handskel.csv");

    printf("Distance matrix created. Results saved to output/\n");
}


#include "matching/handshape.h"
using namespace handshape;

int main(int argc, char** argv)
{
    if (argc < 2) { std::puts("Usage: .\\shapeseg.exe <option> {...}"); return 1; }

    switch (argv[1][0]) {
        case 's':  // Segment
            if (argc < 3) { std::puts("Usage: .\\shapeseg.exe s <file.fbx>"); return 1; }
            segment(argv[2], "segmentation_config.json", "matching_config.json");
            break;
        case 'm':  // Match
            if (argc < 4) { std::puts("Usage: .\\shapeseg.exe m <file.fbx> <segment_idx> {-k k} {-c}"); return 1; }
            {
                // Get optional parameters
                int k = 10;  // Default value
                bool canonicalise = false;  // Default value
                for (int i = 4; i < argc; ++i) {
                    std::string arg = argv[i];
                    if (arg == "-k" && i + 1 < argc) {
                        k = std::stoi(argv[++i]);
                    } else if (arg == "-c") {
                        canonicalise = true;
                    }
                }
                std::vector<double> weights = {1.0, 1.0, 1.0, 1.0, 1.0};

                std::vector<SegmentData> segments = segment(argv[2], "segmentation_config.json", "matching_config.json");
                match("matching_config.json", segments, std::stoi(argv[3]), weights, k, canonicalise);
            }
            break;
        case 'd':  // Distance matrix
            dist_mat("matching_config.json");
            break;
        case 'a':  // Segment + match all segments in one go
            if (argc < 3) { std::puts("Usage: .\\shapeseg.exe a <file.fbx> {-c} {-w <weight1> <weight2> ...}"); return 1; }
            {
                bool canonicalise = false;
                for (int i = 3; i < argc; ++i) if (std::string(argv[i]) == "-c") canonicalise = true;
                std::vector<double> weights = {1.0, 1.0, 1.0, 1.0, 1.0};
                for (int i = 3; i < argc; ++i) {
                    if (std::string(argv[i]) == "-w") {
                        for (int j = i + 1; j < argc; ++j) {
                            try {
                                weights[j - (i + 1)] = std::stod(argv[j]);
                            } catch (...) {
                                break;  // Stop if conversion fails
                            }
                        }
                        break;  // Stop after processing weights
                    }
                }
                printf("Weights: ");
                for (double w : weights) printf("%f ", w);
                match_all(argv[2], canonicalise, weights);
            }
            break;
        case 'b':  // Batch: segment + match all animations listed in a text file
            if (argc < 3) { std::puts("Usage: .\\shapeseg.exe b <list.txt> {-c} {-w <weight1> <weight2> ...}"); return 1; }
            {
                bool canonicalise = false;
                for (int i = 3; i < argc; ++i) if (std::string(argv[i]) == "-c") canonicalise = true;

                std::vector<double> weights = {1.0, 1.0, 1.0, 1.0, 1.0};
                for (int i = 3; i < argc; ++i) {
                    if (std::string(argv[i]) == "-w") {
                        for (int j = i + 1; j < argc; ++j) {
                            try {
                                weights[j - (i + 1)] = std::stod(argv[j]);
                            } catch (...) {
                                break;  // Stop if conversion fails
                            }
                        }
                        break;  // Stop after processing weights
                    }
                }

                match_batch(argv[2], canonicalise, weights);
            }
            break;
        case 't':  // Tester
            {
                // Handshape::print_selection_table();
                class_size();
            }
            break;
        default:
            std::puts("Unknown option. Use 's' for segmentation, 'm' for matching, or 'd' for distance matrix.");
            return 1;
    }

    return 0;
}
