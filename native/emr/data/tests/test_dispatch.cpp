#include "cli.hpp"
#include <stdexcept>
#include <string>
#include <vector>
namespace htmr::emr::data {
int manifest_main(int, char **) { return 10; }
int splits_main(int, char **) { return 11; }
int noisy_main(int, char **) { return 12; }
int humoto_to_smplx_main(int, char **) { return 13; }
int humoto_object_parts_main(int, char **) { return 14; }
int lafan_main(int, char **) { return 15; }
int style_main(int, char **) { return 16; }
int bones_main(int, char **) { return 17; }
int bones_soma_main(int, char **) { return 18; }
int style_soma_main(int, char **) { return 19; }
int lafan_soma_main(int, char **) { return 20; }
} // namespace htmr::emr::data
int main() {
  const std::vector<std::string> names{
      "oakink2-manifest", "bones-seed-splits",   "noisy-inputs",
      "humoto-to-smplx",  "humoto-object-parts", "lafan1-to-smplx",
      "100style-to-smplx", "bones-seed-to-smplx",
      "bones-seed-to-soma", "100style-to-soma", "lafan1-to-soma"};
  for (int i = 0; i < 11; ++i) {
    for (std::string group : {"", "dexterous", "hoi", "locomotion"}) {
      auto command = names[i];
      for (int alias = 0; alias < 2; ++alias) {
        if (alias)
          for (auto &c : command)
            if (c == '-')
              c = '_';
        std::vector<char *> args;
        if (!group.empty())
          args.push_back(group.data());
        args.push_back(command.data());
        if (htmr::emr::data::data_main(args.size(), args.data()) != 10 + i)
          throw std::runtime_error("data dispatch alias mismatch");
      }
    }
  }
  char unknown[] = "unknown";
  char *args[] = {unknown};
  if (htmr::emr::data::data_main(1, args) != 2)
    return 1;
  return 0;
}
