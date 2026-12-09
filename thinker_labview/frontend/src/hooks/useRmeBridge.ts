import { useEffect, useState } from "react";

export interface RmeBridgeMessage {
  version: number;
  timestamp: number;
  type: "status" | "camera" | "event";
  payload: Record<string, unknown>;
}

const SUPPORTED_VERSION = 1;
const MAX_AGE_MS = 5000;

/**
 * RME iframe 状态的可选增强通道。
 * 主状态源是 LabView 后端 REST/WebSocket；这里只接受经过校验的 postMessage。
 */
export function useRmeBridge() {
  const [lastMessage, setLastMessage] = useState<RmeBridgeMessage | null>(null);

  useEffect(() => {
    const onMessage = (event: MessageEvent) => {
      if (event.origin !== window.location.origin) return;
      const data = event.data as Partial<RmeBridgeMessage> | null;
      if (!data || data.version !== SUPPORTED_VERSION) return;
      if (typeof data.timestamp !== "number") return;
      if (Math.abs(Date.now() - data.timestamp) > MAX_AGE_MS) return;
      if (data.type !== "status" && data.type !== "camera" && data.type !== "event") return;
      setLastMessage(data as RmeBridgeMessage);
    };
    window.addEventListener("message", onMessage);
    return () => window.removeEventListener("message", onMessage);
  }, []);

  return { lastMessage };
}
