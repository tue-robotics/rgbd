#ifndef RGBD_UTILITY_HPP_
#define RGBD_UTILITY_HPP_

#include <string>

namespace rgbd
{

/**
 * @brief Get the hostname of the current machine
 * @return hostname or an empty string in case of any error
 */
std::string getHostname();

} // namespace rgbd

#endif // RGBD_UTILITY_HPP_
