#include "frozen_oracle.hpp"
int main(int argc, char **argv) {
  try {
    if (argc > 1 && std::string(argv[1]) == "self-test")
      htmr::emr::eval_test::frozen_export_self_test();
    return htmr::emr::eval_test::parity_main(argc, argv, false);
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
