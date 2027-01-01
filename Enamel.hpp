#pragma once
#include "Shader.hpp"

// Sample the three Model 07 maps using the projected UV basis.
void sampleEnamel(fragment_shader_payload& p, const Eigen::Vector3f& du, const Eigen::Vector3f& dv);
