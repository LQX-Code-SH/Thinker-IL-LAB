const BASE = "/api/v1";

export class ApiError extends Error {
  constructor(
    message: string,
    readonly status: number,
  ) {
    super(message);
    this.name = "ApiError";
  }
}

async function request<T>(path: string, init?: RequestInit): Promise<T> {
  const response = await fetch(`${BASE}${path}`, {
    headers: { "Content-Type": "application/json", ...init?.headers },
    ...init,
  });
  if (!response.ok) {
    const detail = await response.text();
    throw new ApiError(detail || `请求失败: ${response.status}`, response.status);
  }
  return response.json() as Promise<T>;
}

export const api = {
  get: <T>(path: string, signal?: AbortSignal) => request<T>(path, { signal }),
  post: <T>(path: string, body: unknown) =>
    request<T>(path, { method: "POST", body: JSON.stringify(body) }),
  del: <T>(path: string) => request<T>(path, { method: "DELETE" }),
};

export function subscribe<T>(topic: string, onMessage: (payload: T) => void): () => void {
  const protocol = window.location.protocol === "https:" ? "wss:" : "ws:";
  const url = `${protocol}//${window.location.host}${BASE}/ws/${topic}`;
  const socket = new WebSocket(url);
  socket.onmessage = (event: MessageEvent<string>) => {
    try {
      onMessage(JSON.parse(event.data) as T);
    } catch (error) {
      console.error("WebSocket 消息解析失败", error);
    }
  };
  socket.onerror = (error) => console.error("WebSocket 连接失败", error);
  return () => socket.close();
}
