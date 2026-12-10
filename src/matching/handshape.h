#pragma once

#include "lib/types.h"

namespace handshape
{
    class Handshape
    {
    public:
        static std::vector<double> compute_handshape_representation(const HandSkeleton& skeleton, const std::vector<double>& weights);
        static std::vector<double> get_selection_features(const HandSkeleton& skeleton, const SelectionParams& params);
        static SelectionParams calibrate_selection_params(const HandSkeleton& closed_hand, const HandSkeleton& open_hand, double confidence = 0.95);

        static void print_selection_table(const SelectionParams& params = SelectionParams());
    };
}
