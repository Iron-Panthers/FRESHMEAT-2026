package frc.robot.subsystems.autotuner_bridge;

import com.sun.net.httpserver.HttpExchange;
import com.sun.net.httpserver.HttpServer;
import edu.wpi.first.wpilibj.Filesystem;
import java.io.IOException;
import java.io.OutputStream;
import java.net.InetSocketAddress;
import java.nio.file.Files;
import java.nio.file.Path;

/**
 * Hosts the Autotuner dashboard from the robot program itself, the same way PhotonVision/Limelight
 * serve their own UI. Source of truth for the files is {@code src/main/deploy/autotuner-webapp}
 * - the standard GradleRIO deploy directory, so the same static-file-deploy mechanism every other
 * deploy-time file in this project already uses ships it to the roboRIO automatically, and
 * {@link Filesystem#getDeployDirectory()} resolves correctly on both real hardware
 * ({@code /home/lvuser/deploy}) and in simulation (that same path on disk, no copy step needed)
 * with no branching required here.
 *
 * <p>Only starts if {@link frc.robot.Constants#AUTOTUNER_TUNING_MODE} is true, so it costs
 * nothing when Autotuner isn't in use.
 */
public final class AutotunerWebServer {
  private static final int PORT = 5802;
  private HttpServer server;

  public void start() {
    if (!frc.robot.Constants.AUTOTUNER_TUNING_MODE) {
      return;
    }
    Path root = Filesystem.getDeployDirectory().toPath().resolve("autotuner-webapp");
    if (!Files.isDirectory(root)) {
      System.err.println(
          "[Autotuner] " + root.toAbsolutePath() + " not found - check the deploy directory.");
      return;
    }
    try {
      server = HttpServer.create(new InetSocketAddress(PORT), 0);
      server.createContext("/", exchange -> serve(exchange, root));
      server.setExecutor(null);
      server.start();
      System.out.println("[Autotuner] dashboard hosted on http://<robot host>:" + PORT);
    } catch (IOException e) {
      System.err.println("[Autotuner] failed to start dashboard server: " + e.getMessage());
    }
  }

  private static void serve(HttpExchange exchange, Path root) throws IOException {
    String requestPath = exchange.getRequestURI().getPath();
    if (requestPath.equals("/")) requestPath = "/index.html";

    Path file = root.resolve(requestPath.substring(1)).normalize();
    if (!file.startsWith(root) || !Files.isRegularFile(file)) {
      byte[] body = "404 not found".getBytes();
      exchange.sendResponseHeaders(404, body.length);
      try (OutputStream os = exchange.getResponseBody()) {
        os.write(body);
      }
      return;
    }

    exchange.getResponseHeaders().add("Content-Type", contentTypeFor(file));
    byte[] body = Files.readAllBytes(file);
    exchange.sendResponseHeaders(200, body.length);
    try (OutputStream os = exchange.getResponseBody()) {
      os.write(body);
    }
  }

  private static String contentTypeFor(Path file) {
    String name = file.getFileName().toString();
    if (name.endsWith(".html")) return "text/html; charset=utf-8";
    if (name.endsWith(".css")) return "text/css; charset=utf-8";
    if (name.endsWith(".js")) return "text/javascript; charset=utf-8";
    if (name.endsWith(".json")) return "application/json; charset=utf-8";
    return "application/octet-stream";
  }
}
