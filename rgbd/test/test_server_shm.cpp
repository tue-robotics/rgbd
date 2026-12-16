#include "rgbd/server_shm.hpp"
#include "test_server_templ.hpp"

int main(int argc, char** argv)
{
    return main_templ<rgbd::ServerSHM>(argc, argv);
}
