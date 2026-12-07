#include "source_path.hpp"
#include <filesystem>
#include <stdexcept>
#include <iostream>
#include <unistd.h>
int main() {
 namespace fs=std::filesystem;
 const auto dir=fs::weakly_canonical(fs::temp_directory_path())/("htmr-source-path-"+std::to_string(getpid()));
 struct Cleanup { fs::path path; ~Cleanup(){fs::remove_all(path);} } cleanup{dir};
 fs::create_directories(dir/"repo/data");
 fs::create_directories(dir/"storage/child");
 fs::create_directory_symlink(dir/"storage/child",dir/"repo/data/link");
 fs::create_directory_symlink(dir/"repo/data",dir/"alias");
 fs::create_directory_symlink(dir/"repo",dir/"repo-link");
 auto check=[&](const fs::path& path,const fs::path& data,const fs::path& repo,
                const std::string& source,const std::string& root) {
  auto actual=htmr::emr::human_source_path(path,data,repo);
  if(actual.first!=source||actual.second!=root)
   throw std::runtime_error(path.string()+": actual "+actual.first+" / "+actual.second+
                            "; expected "+source+" / "+root);
 };
 check(dir/"repo/data/link/clip.npz",dir/"repo/data",dir/"repo","link/clip.npz","data");
 check(dir/"repo/data/link/../clip.npz",dir/"repo/data",dir/"repo","clip.npz","unknown");
 check(dir/"repo/data/link/../clip.npz",dir/"storage",dir/"repo","clip.npz","data");
 check(dir/"alias/clip.npz",dir/"repo/data",dir/"repo","clip.npz","data");
 check(dir/"repo/data/../clip.npz",dir/"repo/data",dir/"repo","clip.npz","repo");
 check(dir/"repo/data",dir/"repo/data",dir/"repo",".","data");
 check(fs::relative(dir,fs::current_path())/"repo/data/link/clip.npz",dir/"repo/data",dir/"repo","link/clip.npz","data");
 check(dir/"repo/data/clip.npz",{},dir/"repo","data/clip.npz","repo");
 check(dir/"repo-link/data/clip.npz",dir/"repo-link/data",dir/"repo-link","clip.npz","data");
 check(dir/"repo-link/data/link/../clip.npz",dir/"repo-link/data",dir/"repo-link","clip.npz","unknown");
 const auto original_cwd=fs::current_path();
 fs::current_path(dir/"alias");
 auto cwd_result=htmr::emr::human_source_path("link/clip.npz",".","..");
 fs::current_path(original_cwd);
 if(cwd_result.first!="link/clip.npz"||cwd_result.second!="data")
  throw std::runtime_error("cwd symlink spelling: actual "+cwd_result.first+" / "+cwd_result.second);
 std::cout<<"source/source_root exact path contract: 11 cases\n";
}
