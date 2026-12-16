#include "rgbd/server_rgbd.hpp"
#include "test_server_templ.hpp"

int main(int argc, char** argv)
{
    return main_templ<rgbd::ServerRGBD>(argc, argv);
}
