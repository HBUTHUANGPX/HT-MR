#include "umr/robot_xml.hpp"
#include <algorithm>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <libxml/parser.h>
#include <libxml/tree.h>
#include <memory>
namespace umr {
namespace {
namespace fs = std::filesystem;
std::string prop(xmlNode *n, const char *name) {
  auto *p = xmlGetProp(n, BAD_CAST name);
  if (!p)
    return {};
  std::string value(reinterpret_cast<char *>(p));
  xmlFree(p);
  return value;
}
std::string tag(xmlNode *n) { return reinterpret_cast<const char *>(n->name); }
void attr(xmlNode *n, const char *k, const std::string &v) {
  xmlSetProp(n, BAD_CAST k, BAD_CAST v.c_str());
}
xmlNode *child(xmlNode *n, const char *name) {
  for (auto *c = n->children; c; c = c->next)
    if (c->type == XML_ELEMENT_NODE && tag(c) == name)
      return c;
  return nullptr;
}
std::string lower(std::string s) {
  for (char &c : s)
    c = std::tolower(static_cast<unsigned char>(c));
  return s;
}
void bodies(xmlNode *n, std::vector<xmlNode *> &out) {
  if (n->type == XML_ELEMENT_NODE && tag(n) == "body")
    out.push_back(n);
  for (auto *c = n->children; c; c = c->next)
    bodies(c, out);
}
bool freejoint(xmlNode *b) {
  for (auto *c = b->children; c; c = c->next)
    if (c->type == XML_ELEMENT_NODE &&
        (tag(c) == "freejoint" ||
         (tag(c) == "joint" && lower(prop(c, "type")) == "free")))
      return true;
  return false;
}
xmlNode *inertial() {
  auto *n = xmlNewNode(nullptr, BAD_CAST "inertial");
  attr(n, "pos", "0 0 0");
  attr(n, "mass", "0.001");
  attr(n, "diaginertia", "1e-6 1e-6 1e-6");
  return n;
}
std::string escape(const std::string &s, bool attribute) {
  std::string out;
  for (char c : s) {
    if (c == '&')
      out += "&amp;";
    else if (c == '<')
      out += "&lt;";
    else if (c == '>')
      out += "&gt;";
    else if (attribute && c == '"')
      out += "&quot;";
    else if (attribute && c == '\n')
      out += "&#10;";
    else if (attribute && c == '\r')
      out += "&#13;";
    else if (attribute && c == '\t')
      out += "&#09;";
    else
      out += c;
  }
  return out;
}
void serialize(xmlNode *n, std::ostream &out) {
  if (n->type == XML_TEXT_NODE || n->type == XML_CDATA_SECTION_NODE) {
    if (n->content)
      out << escape(reinterpret_cast<char *>(n->content), false);
    return;
  }
  if (n->type != XML_ELEMENT_NODE)
    return;
  out << '<' << tag(n);
  for (auto *a = n->properties; a; a = a->next)
    out << ' ' << reinterpret_cast<const char *>(a->name) << "=\""
        << escape(prop(n, reinterpret_cast<const char *>(a->name)), true)
        << '"';
  bool has = false;
  for (auto *c = n->children; c; c = c->next)
    if (c->type == XML_ELEMENT_NODE || c->type == XML_TEXT_NODE ||
        c->type == XML_CDATA_SECTION_NODE)
      has = true;
  if (!has) {
    out << " />";
    return;
  }
  out << '>';
  for (auto *c = n->children; c; c = c->next)
    serialize(c, out);
  out << "</" << tag(n) << '>';
}
fs::path asset_path(std::string value, const fs::path &source,
                    const fs::path &base, const fs::path &root) {
  fs::path path(value);
  if (path.is_absolute()) {
    std::vector<fs::path> parts;
    for (const auto &part : path)
      parts.push_back(part);
    for (size_t i = parts.size(); i-- > 0;)
      if (parts[i] == "assets") {
        auto candidate = root / "assets";
        for (size_t j = i + 1; j < parts.size(); ++j)
          candidate /= parts[j];
        if (fs::exists(candidate))
          return candidate;
        break;
      }
    return path;
  }
  if (path.parent_path().empty() && !base.empty())
    return base / path;
  return source.parent_path() / path;
}
} // namespace
std::filesystem::path prepare_robot_xml(const Value &args,
                                        const std::filesystem::path &root) {
  namespace fs = std::filesystem;
  fs::path source = args.find("robot_xml")->text;
  if (auto *p = args.find("force_no_floating_root"); p && p->truth())
    return source;
  auto robot = robot_config(*args.find("config_data"));
  Value empty = Value::object();
  auto *policy = robot.find("xml_policy");
  if (!policy || !policy->truth())
    policy = &empty;
  if (auto *p = policy->find("add_freejoint_root");
      p && p->kind == Value::Kind::Bool && !p->boolean)
    return source;
  auto name = [&](const char *key, const std::string &fallback) {
    auto *p = policy->find(key);
    return p ? p->text : fallback;
  };
  fs::path result_output = args.find("out")->text;
  result_output.replace_extension(".floating_mjcf.xml");
  fs::path output = source.parent_path() / result_output.filename();
  const char *generated = std::getenv("UMR_GENERATED_MJCF_DIR");
  const bool explicit_directory = generated && *generated;
  if (explicit_directory)
    output = fs::path(generated) / result_output.filename();
  std::unique_ptr<xmlDoc, decltype(&xmlFreeDoc)> doc(
      xmlReadFile(source.c_str(), nullptr, XML_PARSE_NONET), xmlFreeDoc);
  if (!doc)
    throw Error("ParseError", "Cannot parse MJCF: " + source.string());
  auto *xml = xmlDocGetRootElement(doc.get());
  auto *world = child(xml, "worldbody");
  if (!world)
    throw Error("ValueError", "MJCF missing worldbody: " + source.string());
  std::vector<xmlNode *> all;
  bodies(xml, all);
  if (std::none_of(all.begin(), all.end(), freejoint)) {
    auto body_name =
        name("floating_root_body", robot.find("name")->text + "_float_root");
    auto *body = xmlNewNode(nullptr, BAD_CAST "body");
    attr(body, "name", body_name);
    attr(body, "pos", "0 0 0");
    xmlAddChild(body, inertial());
    auto *joint = xmlNewNode(nullptr, BAD_CAST "freejoint");
    attr(joint, "name", name("floating_freejoint", body_name + "_freejoint"));
    xmlAddChild(body, joint);
    for (auto *c = world->children; c;) {
      auto *next = c->next;
      bool move = c->type == XML_ELEMENT_NODE && tag(c) == "body";
      if (c->type == XML_ELEMENT_NODE && tag(c) == "geom") {
        auto label = lower(prop(c, "name"));
        move = label.find("floor") == std::string::npos &&
               label.find("ground") == std::string::npos &&
               lower(prop(c, "type")) != "plane" && !prop(c, "mesh").empty();
      }
      if (move) {
        xmlUnlinkNode(c);
        xmlAddChild(body, c);
        while (next && (next->type == XML_TEXT_NODE ||
                        next->type == XML_CDATA_SECTION_NODE)) {
          auto *tail = next;
          next = next->next;
          xmlUnlinkNode(tail);
          xmlAddChild(body, tail);
        }
      }
      c = next;
    }
    xmlAddChild(world, body);
  }
  all.clear();
  bodies(xml, all);
  for (auto *b : all)
    if (freejoint(b) && !child(b, "inertial")) {
      auto *c = b->children;
      while (c && c->type != XML_ELEMENT_NODE)
        c = c->next;
      if (c)
        xmlAddPrevSibling(c, inertial());
      else
        xmlAddChild(b, inertial());
    }
  auto *compiler = child(xml, "compiler");
  fs::path meshbase, texturebase;
  if (compiler) {
    auto base = [&](const char *key) {
      fs::path p = prop(compiler, key);
      return p.empty() || p.is_absolute() ? p : source.parent_path() / p;
    };
    meshbase = base("meshdir");
    texturebase = base("texturedir");
  }
  for (auto *a = xml->children; a; a = a->next)
    if (a->type == XML_ELEMENT_NODE && tag(a) == "asset")
      for (auto *c = a->children; c; c = c->next)
        if (c->type == XML_ELEMENT_NODE &&
            (tag(c) == "mesh" || tag(c) == "texture")) {
          auto file = prop(c, "file");
          if (!file.empty())
            attr(
                c, "file",
                fs::weakly_canonical(
                    asset_path(file, source,
                               tag(c) == "mesh" ? meshbase : texturebase, root))
                    .string());
        }
  if (compiler) {
    xmlUnsetProp(compiler, BAD_CAST "meshdir");
    xmlUnsetProp(compiler, BAD_CAST "texturedir");
  }
  auto make_parent = [&] {
    std::error_code ec;
    if (!output.parent_path().empty())
      fs::create_directories(output.parent_path(), ec);
    if (ec)
      throw Error("OSError", "Cannot create MJCF directory " +
                                  output.parent_path().string() + ": " + ec.message());
  };
  if (explicit_directory)
    make_parent();
  errno = 0;
  std::ofstream file(output);
  int write_error = errno;
  // Preserve the original beside-source contract wherever it is writable.
  // Read-only deployments may generate beside the requested result instead.
  if (!file && !explicit_directory &&
      (write_error == EROFS || write_error == EACCES || write_error == EPERM) &&
      fs::absolute(output).lexically_normal() !=
          fs::absolute(result_output).lexically_normal()) {
    output = result_output;
    make_parent();
    file.clear();
    errno = 0;
    file.open(output);
    write_error = errno;
  }
  if (!file)
    throw Error("OSError", "Cannot write MJCF " + output.string() + ": " +
                               std::strerror(write_error));
  if (fs::absolute(output).parent_path().lexically_normal() !=
      fs::absolute(source).parent_path().lexically_normal()) {
    // Includes are resolved relative to the generated XML. Keep their original
    // base when the generated file moves, without altering writable defaults.
    auto relocate_includes = [&](auto &&self, xmlNode *node) -> void {
      if (node->type == XML_ELEMENT_NODE && tag(node) == "include") {
        fs::path path = prop(node, "file");
        if (!path.empty() && path.is_relative())
          attr(node, "file", fs::absolute(source.parent_path() / path)
                                 .lexically_normal().string());
      }
      for (auto *c = node->children; c; c = c->next)
        self(self, c);
    };
    relocate_includes(relocate_includes, xml);
  }
  serialize(xml, file);
  file.close();
  if (!file)
    throw Error("OSError", "Cannot finish writing MJCF " + output.string());
  return output;
}
} // namespace umr
