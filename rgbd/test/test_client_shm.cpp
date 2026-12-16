#include "rgbd/client_shm.hpp"
#include "test_client_templ.hpp"

int main(int argc, char** argv)
{
    return main_templ<rgbd::ClientSHM>(argc, argv);
}
