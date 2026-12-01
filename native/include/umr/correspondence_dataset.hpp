#pragma once
#include "umr/config.hpp"
#include "umr/soma_reader.hpp"
#include <ATen/ATen.h>
namespace umr {
struct CorrespondenceTemplate {
  std::string type, gender, name;
  at::Tensor betas;
  std::shared_ptr<SomaRaw> soma_sequence;
};
CorrespondenceTemplate
correspondence_template_config(const Value &, const std::filesystem::path &);
void build_adapt_correspondence_dataset(const Value &,
                                        const std::filesystem::path &,
                                        const std::filesystem::path &);
void build_correspondence_dataset(const Value &config,
                                  const std::filesystem::path &root,
                                  const std::filesystem::path &output);
} // namespace umr
