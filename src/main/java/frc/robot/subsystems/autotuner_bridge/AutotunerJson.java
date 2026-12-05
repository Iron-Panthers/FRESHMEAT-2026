package frc.robot.subsystems.autotuner_bridge;

import java.util.LinkedHashMap;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * Hand-rolled, deliberately tiny JSON helper for the flat, known-shape objects exchanged with the
 * Autotuner dashboard (see Autotuner/NT_SCHEMA.md) - no nesting beyond one level, so a full JSON
 * library isn't worth pulling in just for this bridge.
 */
final class AutotunerJson {
  private AutotunerJson() {}

  static Double getDouble(String json, String key) {
    if (json == null) return null;
    Matcher m = Pattern.compile("\"" + key + "\"\\s*:\\s*(-?[0-9.eE+-]+)").matcher(json);
    return m.find() ? Double.valueOf(m.group(1)) : null;
  }

  static Long getLong(String json, String key) {
    Double d = getDouble(json, key);
    return d == null ? null : d.longValue();
  }

  static Boolean getBoolean(String json, String key) {
    if (json == null) return null;
    Matcher m = Pattern.compile("\"" + key + "\"\\s*:\\s*(true|false)").matcher(json);
    return m.find() ? Boolean.valueOf(m.group(1)) : null;
  }

  static String getString(String json, String key) {
    if (json == null) return null;
    Matcher m = Pattern.compile("\"" + key + "\"\\s*:\\s*\"([^\"]*)\"").matcher(json);
    return m.find() ? m.group(1) : null;
  }

  /** Parses a flat JSON array of numbers, e.g. "followerCanIds":[12,13] - empty if absent. */
  static long[] getLongArray(String json, String key) {
    if (json == null) return new long[0];
    Matcher m = Pattern.compile("\"" + key + "\"\\s*:\\s*\\[([^\\]]*)\\]").matcher(json);
    if (!m.find()) return new long[0];
    String inner = m.group(1).trim();
    if (inner.isEmpty()) return new long[0];
    String[] parts = inner.split(",");
    long[] result = new long[parts.length];
    for (int i = 0; i < parts.length; i++) result[i] = Long.parseLong(parts[i].trim());
    return result;
  }

  /** Wraps an already-built JSON fragment so {@link #object} embeds it unescaped, not as a string. */
  static Raw raw(String json) {
    return new Raw(json);
  }

  static final class Raw {
    final String json;

    private Raw(String json) {
      this.json = json;
    }
  }

  /**
   * Builds a flat JSON object from alternating key/value args, e.g. object("pass", true, "message",
   * "ok"). A value wrapped with {@link #raw} is embedded as-is (for nested arrays/objects).
   */
  static String object(Object... keyValuePairs) {
    Map<String, Object> fields = new LinkedHashMap<>();
    for (int i = 0; i < keyValuePairs.length - 1; i += 2) {
      fields.put(String.valueOf(keyValuePairs[i]), keyValuePairs[i + 1]);
    }
    StringBuilder sb = new StringBuilder("{");
    boolean first = true;
    for (var entry : fields.entrySet()) {
      if (!first) sb.append(",");
      first = false;
      sb.append('"').append(entry.getKey()).append("\":");
      Object v = entry.getValue();
      if (v instanceof Raw r) {
        sb.append(r.json);
      } else if (v instanceof String s) {
        sb.append('"').append(s.replace("\"", "'")).append('"');
      } else {
        sb.append(v);
      }
    }
    return sb.append("}").toString();
  }
}
