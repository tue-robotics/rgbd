#ifndef RGBD_SERIALIZATION_HPP_
#define RGBD_SERIALIZATION_HPP_

#include <tue/serialization/input_archive.hpp>
#include <tue/serialization/output_archive.hpp>

#include "rgbd/image.hpp"

namespace rgbd
{

class Image;

// SERIALIZATION

bool serialize(const Image& image,
               tue::serialization::OutputArchive& a,
               RGBStorageType rgb_type = RGBStorageType::RGB_STORAGE_JPG,
               DepthStorageType depth_type = DepthStorageType::DEPTH_STORAGE_PNG);

// DESERIALIZATION

bool deserialize(tue::serialization::InputArchive& a, Image& image);

} // namespace rgbd

#endif // RGBD_SERIALIZATION_HPP_
