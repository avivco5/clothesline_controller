import { Transport, ESPLoader } from "esptool-js";
import MD5 from "crypto-js/md5";
import WordArray from "crypto-js/lib-typedarrays";

// Hex MD5 of the exact image esptool-js writes, so writeFlash() reads the
// flash back and throws if it doesn't match (instead of reporting success).
function md5Hex(image) {
  return MD5(WordArray.create(image)).toString();
}

function sleep(ms) {
  return new Promise((resolve) => setTimeout(resolve, ms));
}

async function flashFirmware(firmwareBytes, onEvent) {
  if (!("serial" in navigator)) {
    throw new Error("unsupported");
  }
  if (!window.isSecureContext) {
    throw new Error("not-allowed");
  }

  const port = await navigator.serial.requestPort();

  const terminal = {
    clean() {},
    write(str) {
      onEvent({ type: "log", message: str });
    },
    writeLine(str) {
      onEvent({ type: "log", message: str });
    },
  };

  const transport = new Transport(port);
  const loader = new ESPLoader({
    transport,
    baudrate: 115200,
    romBaudrate: 115200,
    terminal,
  });

  onEvent({ type: "state", state: "connecting" });
  await loader.main();

  onEvent({ type: "state", state: "writing" });
  await loader.writeFlash({
    fileArray: [{ data: firmwareBytes, address: 0 }],
    flashSize: "keep",
    // Wipe the whole chip first: no leftover firmware and no settings saved
    // in flash by a previous version — the board boots on compiled defaults.
    eraseAll: true,
    compress: true,
    calculateMD5Hash: md5Hex,
    reportProgress(fileIndex, written, total) {
      onEvent({ type: "progress", written, total });
    },
  });

  onEvent({ type: "state", state: "resetting" });
  await transport.setRTS(true);
  await sleep(100);
  await loader.after();
  await transport.disconnect();

  onEvent({ type: "state", state: "done" });
}

window.ClotheslineFlasher = { flashFirmware };
