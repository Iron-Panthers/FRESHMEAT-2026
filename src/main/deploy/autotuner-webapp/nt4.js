// Minimal NT4 (NetworkTables 4) client, implemented from the public NT4
// protocol spec: a WebSocket using subprotocol
// "v4.1.networktables.first.wpi.edu", JSON text frames for control messages
// (publish/subscribe/announce/...) and MessagePack binary frames for value
// updates, each update encoded as the 4-tuple [topicId, timestampMicros,
// typeId, value].
//
// Deliberately small: just enough msgpack + NT4 control-message handling to
// subscribe to topics and publish values from a browser, with zero external
// libraries (so it can be dropped on the roboRIO with no npm step).

const NT4_TYPE = {
  BOOLEAN: 0,
  DOUBLE: 1,
  INT: 2,
  FLOAT: 3,
  STRING: 4,
  RAW: 5,
  BOOLEAN_ARRAY: 16,
  DOUBLE_ARRAY: 17,
  INT_ARRAY: 18,
  FLOAT_ARRAY: 19,
  STRING_ARRAY: 20,
};

const NT4_TYPESTR = {
  [NT4_TYPE.BOOLEAN]: "boolean",
  [NT4_TYPE.DOUBLE]: "double",
  [NT4_TYPE.INT]: "int",
  [NT4_TYPE.FLOAT]: "float",
  [NT4_TYPE.STRING]: "string",
  [NT4_TYPE.RAW]: "raw",
  [NT4_TYPE.BOOLEAN_ARRAY]: "boolean[]",
  [NT4_TYPE.DOUBLE_ARRAY]: "double[]",
  [NT4_TYPE.INT_ARRAY]: "int[]",
  [NT4_TYPE.FLOAT_ARRAY]: "float[]",
  [NT4_TYPE.STRING_ARRAY]: "string[]",
};

// ---- Minimal MessagePack (just the subset NT4 actually uses) ----

const MsgPack = {
  encode(value) {
    const bytes = [];
    MsgPack._encodeValue(value, bytes);
    return new Uint8Array(bytes);
  },

  _encodeValue(v, out) {
    if (v === null || v === undefined) {
      out.push(0xc0);
    } else if (typeof v === "boolean") {
      out.push(v ? 0xc3 : 0xc2);
    } else if (typeof v === "number") {
      if (Number.isInteger(v) && v >= 0 && v <= 127) {
        out.push(v);
      } else if (Number.isInteger(v) && v >= -32 && v < 0) {
        out.push(0x100 + v);
      } else if (Number.isInteger(v) && v >= 0 && v <= 0xffffffff) {
        out.push(0xce, (v >>> 24) & 0xff, (v >>> 16) & 0xff, (v >>> 8) & 0xff, v & 0xff);
      } else if (Number.isInteger(v) && v < 0 && v >= -0x80000000) {
        out.push(0xd2, (v >>> 24) & 0xff, (v >>> 16) & 0xff, (v >>> 8) & 0xff, v & 0xff);
      } else {
        // float64 fallback — covers doubles and large/unsafe integers (e.g. microsecond timestamps).
        const buf = new ArrayBuffer(8);
        new DataView(buf).setFloat64(0, v, false);
        out.push(0xcb, ...new Uint8Array(buf));
      }
    } else if (typeof v === "string") {
      const strBytes = new TextEncoder().encode(v);
      if (strBytes.length < 32) {
        out.push(0xa0 | strBytes.length);
      } else if (strBytes.length < 256) {
        out.push(0xd9, strBytes.length);
      } else {
        out.push(0xda, (strBytes.length >>> 8) & 0xff, strBytes.length & 0xff);
      }
      out.push(...strBytes);
    } else if (Array.isArray(v)) {
      if (v.length < 16) {
        out.push(0x90 | v.length);
      } else {
        out.push(0xdc, (v.length >>> 8) & 0xff, v.length & 0xff);
      }
      for (const item of v) MsgPack._encodeValue(item, out);
    } else if (v instanceof Uint8Array) {
      if (v.length < 256) {
        out.push(0xc4, v.length);
      } else {
        out.push(0xc5, (v.length >>> 8) & 0xff, v.length & 0xff);
      }
      out.push(...v);
    } else {
      throw new Error("MsgPack.encode: unsupported value " + v);
    }
  },

  // Decodes a buffer that may contain several concatenated top-level values
  // (NT4 binary frames pack multiple [id, ts, type, value] tuples back to back).
  decodeAll(buffer) {
    const view = new DataView(buffer instanceof ArrayBuffer ? buffer : buffer.buffer, buffer.byteOffset ?? 0, buffer.byteLength);
    const results = [];
    let offset = 0;
    while (offset < view.byteLength) {
      const [value, next] = MsgPack._decodeValue(view, offset);
      results.push(value);
      offset = next;
    }
    return results;
  },

  _decodeValue(view, offset) {
    const byte = view.getUint8(offset);

    if (byte <= 0x7f) return [byte, offset + 1];
    if (byte >= 0xe0) return [byte - 0x100, offset + 1];
    if (byte === 0xc0) return [null, offset + 1];
    if (byte === 0xc2) return [false, offset + 1];
    if (byte === 0xc3) return [true, offset + 1];

    if (byte === 0xcc) return [view.getUint8(offset + 1), offset + 2];
    if (byte === 0xcd) return [view.getUint16(offset + 1, false), offset + 3];
    if (byte === 0xce) return [view.getUint32(offset + 1, false), offset + 5];
    if (byte === 0xcf) return [Number(view.getBigUint64(offset + 1, false)), offset + 9];

    if (byte === 0xd0) return [view.getInt8(offset + 1), offset + 2];
    if (byte === 0xd1) return [view.getInt16(offset + 1, false), offset + 3];
    if (byte === 0xd2) return [view.getInt32(offset + 1, false), offset + 5];
    if (byte === 0xd3) return [Number(view.getBigInt64(offset + 1, false)), offset + 9];

    if (byte === 0xca) return [view.getFloat32(offset + 1, false), offset + 5];
    if (byte === 0xcb) return [view.getFloat64(offset + 1, false), offset + 9];

    if ((byte & 0xe0) === 0xa0) {
      const len = byte & 0x1f;
      return [MsgPack._readStr(view, offset + 1, len), offset + 1 + len];
    }
    if (byte === 0xd9) {
      const len = view.getUint8(offset + 1);
      return [MsgPack._readStr(view, offset + 2, len), offset + 2 + len];
    }
    if (byte === 0xda) {
      const len = view.getUint16(offset + 1, false);
      return [MsgPack._readStr(view, offset + 3, len), offset + 3 + len];
    }

    if (byte === 0xc4) {
      const len = view.getUint8(offset + 1);
      return [new Uint8Array(view.buffer, view.byteOffset + offset + 2, len), offset + 2 + len];
    }
    if (byte === 0xc5) {
      const len = view.getUint16(offset + 1, false);
      return [new Uint8Array(view.buffer, view.byteOffset + offset + 3, len), offset + 3 + len];
    }

    if ((byte & 0xf0) === 0x90 || byte === 0xdc || byte === 0xdd) {
      let len, next;
      if ((byte & 0xf0) === 0x90) {
        len = byte & 0x0f;
        next = offset + 1;
      } else if (byte === 0xdc) {
        len = view.getUint16(offset + 1, false);
        next = offset + 3;
      } else {
        len = view.getUint32(offset + 1, false);
        next = offset + 5;
      }
      const arr = [];
      for (let i = 0; i < len; i++) {
        const [item, after] = MsgPack._decodeValue(view, next);
        arr.push(item);
        next = after;
      }
      return [arr, next];
    }

    throw new Error("MsgPack.decode: unsupported byte 0x" + byte.toString(16) + " at offset " + offset);
  },

  _readStr(view, offset, len) {
    return new TextDecoder().decode(new Uint8Array(view.buffer, view.byteOffset + offset, len));
  },
};

// ---- NT4 client ----

class NT4Client {
  /**
   * @param {string} appName identity string sent to the NT4 server
   * @param {(topic: {name:string,id:number,type:number}) => void} onTopicAnnounced
   * @param {(topicName: string, value: any, timestampMicros: number) => void} onValue
   * @param {() => void} onConnected
   * @param {() => void} onDisconnected
   */
  constructor(appName, onTopicAnnounced, onValue, onConnected, onDisconnected) {
    this.appName = appName;
    this.onTopicAnnounced = onTopicAnnounced ?? (() => {});
    this.onValue = onValue ?? (() => {});
    this.onConnected = onConnected ?? (() => {});
    this.onDisconnected = onDisconnected ?? (() => {});

    this.ws = null;
    this.topicsByName = new Map(); // name -> {id, type}
    this.topicsById = new Map(); // id -> name
    this.nextPubUid = 1;
    this.nextSubUid = 1;
    this.publications = new Map(); // name -> {pubuid, type}
  }

  connect(hostAndPort) {
    const url = `ws://${hostAndPort}/nt/${encodeURIComponent(this.appName)}`;
    this.ws = new WebSocket(url, "v4.1.networktables.first.wpi.edu");
    this.ws.binaryType = "arraybuffer";

    this.ws.onopen = () => this.onConnected();
    this.ws.onclose = () => this.onDisconnected();
    this.ws.onerror = () => this.onDisconnected();

    this.ws.onmessage = (event) => {
      if (typeof event.data === "string") {
        this._handleControlMessages(JSON.parse(event.data));
      } else {
        this._handleBinaryFrame(event.data);
      }
    };
  }

  disconnect() {
    this.ws?.close();
  }

  get isConnected() {
    return this.ws?.readyState === WebSocket.OPEN;
  }

  _handleControlMessages(messages) {
    for (const msg of messages) {
      if (msg.method === "announce") {
        const p = msg.params;
        this.topicsByName.set(p.name, { id: p.id, type: this._typeIdFor(p.type) });
        this.topicsById.set(p.id, p.name);
        this.onTopicAnnounced({ name: p.name, id: p.id, type: this._typeIdFor(p.type) });
      } else if (msg.method === "unannounce") {
        const name = msg.params.name;
        const t = this.topicsByName.get(name);
        if (t) this.topicsById.delete(t.id);
        this.topicsByName.delete(name);
      }
    }
  }

  _typeIdFor(typeStr) {
    const entry = Object.entries(NT4_TYPESTR).find(([, s]) => s === typeStr);
    return entry ? Number(entry[0]) : NT4_TYPE.DOUBLE;
  }

  _handleBinaryFrame(buffer) {
    const tuples = MsgPack.decodeAll(buffer);
    for (const tuple of tuples) {
      const [id, timestampMicros, , value] = tuple;
      const name = this.topicsById.get(id);
      if (name) this.onValue(name, value, timestampMicros);
    }
  }

  _send(obj) {
    if (this.isConnected) this.ws.send(JSON.stringify([obj]));
  }

  /** Subscribe to one or more topic names/prefixes (prefix=true matches NT "/Autotuner" style trees). */
  subscribe(topics, { prefix = false, all = false } = {}) {
    const subuid = this.nextSubUid++;
    this._send({
      method: "subscribe",
      params: { topics, subuid, options: { prefix, all, topicsonly: false } },
    });
    return subuid;
  }

  /** Declare that we will publish a topic, so the server accepts our value updates for it. */
  publishTopic(name, typeId) {
    const pubuid = this.nextPubUid++;
    this.publications.set(name, { pubuid, type: typeId });
    this._send({
      method: "publish",
      params: { name, pubuid, type: NT4_TYPESTR[typeId] },
    });
    return pubuid;
  }

  unpublishTopic(name) {
    const pub = this.publications.get(name);
    if (!pub) return;
    this._send({ method: "unpublish", params: { pubuid: pub.pubuid } });
    this.publications.delete(name);
  }

  /** Send a value update for a topic we've already published. */
  setValue(name, value) {
    const pub = this.publications.get(name);
    if (!pub || !this.isConnected) return;
    const timestampMicros = Math.round(performance.now() * 1000);
    const encoded = MsgPack.encode([pub.pubuid, timestampMicros, pub.type, value]);
    this.ws.send(encoded);
  }
}

window.NT4 = { Client: NT4Client, TYPE: NT4_TYPE };
