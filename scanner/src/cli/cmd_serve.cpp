#include <iostream>
#include "cli/commands.hpp"
#include "cli/signals.hpp"
#include "web/server.hpp"
namespace scanner {
int run_serve(const Config& cfg, const ServeOptions& o) {
  web::ServerOptions so;
  so.cfg = cfg;
  so.config_path = o.config_path;
  so.config_error = o.config_error;
  so.cli = o.cli;
  so.web_root = o.web_root;
  so.three_root = o.three_root;
  web::Server server(so);
  // systemd stop / Ctrl-C: cancel the running job (SIGTERM, SIGKILL after 5 s, then `scanner off`, bounded), then
  // the default action ends the server.
  SignalCleanupScope sig([&server] { server.jobs().cancel(); });
  if (!server.bind(o.bind, o.port)) {
    std::cerr << "scanner: serve: cannot listen on " << o.bind << ":" << o.port << "\n";
    return kExitFail;
  }
  std::cout << "scanner: serving on http://" << o.bind << ":" << o.port << "/" << std::endl;
  server.listen_after_bind();
  return kExitOk;
}
}  // namespace scanner
