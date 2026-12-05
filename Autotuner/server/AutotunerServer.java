import com.sun.net.httpserver.HttpExchange;
import com.sun.net.httpserver.HttpHandler;
import com.sun.net.httpserver.HttpServer;

import java.io.IOException;
import java.io.OutputStream;
import java.net.InetSocketAddress;
import java.nio.file.Files;
import java.nio.file.Path;

/**
 * Standalone static file server for the Autotuner webapp. Zero third-party
 * dependencies — only the JDK's built-in com.sun.net.httpserver — so it can
 * run on the roboRIO's JVM without pulling in any vendordep.
 *
 * Not wired into robot code. Run it by hand:
 *   javac AutotunerServer.java -d out
 *   java -cp out AutotunerServer <webappDir> <port>
 */
public final class AutotunerServer {

  public static void main(String[] args) throws IOException {
    Path root = Path.of(args.length > 0 ? args[0] : "webapp").toAbsolutePath().normalize();
    // 5800-5810 (TCP/UDP) is the FRC Game Manual's "Team Use" port range — same block
    // PhotonVision/Limelight host their dashboards in. 5810 is NT4 and 5802 is where
    // AutotunerWebServer hosts this same page from the robot itself, so default here to
    // something else in-range for consistency; harmless to override since this script never
    // crosses the field network anyway (it only serves to your own browser).
    int port = args.length > 1 ? Integer.parseInt(args[1]) : 5800;

    if (!Files.isDirectory(root)) {
      System.err.println("Webapp directory not found: " + root);
      System.exit(1);
    }

    HttpServer server = HttpServer.create(new InetSocketAddress(port), 0);
    server.createContext("/", new StaticFileHandler(root));
    server.setExecutor(null);
    server.start();

    System.out.println("Autotuner dashboard serving " + root + " on http://0.0.0.0:" + port);
  }

  private record StaticFileHandler(Path root) implements HttpHandler {
    @Override
    public void handle(HttpExchange exchange) throws IOException {
      String requestPath = exchange.getRequestURI().getPath();
      if (requestPath.equals("/")) {
        requestPath = "/index.html";
      }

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
      if (name.endsWith(".svg")) return "image/svg+xml";
      return "application/octet-stream";
    }
  }
}
