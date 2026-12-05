#include "zlac8015d.hpp"

#include <cstdlib>
#include <string>

int main(int argc, char ** argv)
{
  if (argc != 3) {
    return EXIT_FAILURE;
  }
  try {
    const std::string node_argument = argv[2];
    std::size_t parsed = 0;
    const int node_id = std::stoi(node_argument, &parsed);
    if (parsed != node_argument.size() || node_id < 1 || node_id > 127) {
      return EXIT_FAILURE;
    }
    tuzibot::SocketCan bus(argv[1], 0x580 + node_id);
    tuzibot::Zlac8015d drive(bus, node_id);
    return drive.ready_for_activation() ? EXIT_SUCCESS : EXIT_FAILURE;
  } catch (const std::exception &) {
    return EXIT_FAILURE;
  }
}
