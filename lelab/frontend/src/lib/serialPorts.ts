/**
 * Filter raw `/available-ports` output so USB/serial ports surface cleanly
 * without dozens of Linux virtual consoles (`/dev/tty0..63`) or unused UARTs.
 */
export function filterSelectableSerialPorts(ports: readonly string[]): string[] {
  const unique = Array.from(new Set(ports.filter((port) => !/^\/dev\/tty(?:\d*|printk)$/.test(port))));
  const nonLegacyUart = unique.filter((port) => !/^\/dev\/ttyS\d+$/.test(port));
  return nonLegacyUart.length > 0 ? nonLegacyUart : unique;
}
import { apiRequest, type Fetcher } from "@/lib/apiClient";


export async function listSelectableSerialPorts(baseUrl: string, fetcher: Fetcher, signal?: AbortSignal) {
  const result = await apiRequest<{ status: string; ports?: string[]; message?: string }>(
    baseUrl, fetcher, "/available-ports", { signal, action: "List serial ports" },
  );
  if (result.status !== "success") throw new Error(result.message || "Could not list serial ports.");
  return filterSelectableSerialPorts(result.ports ?? []);
}
