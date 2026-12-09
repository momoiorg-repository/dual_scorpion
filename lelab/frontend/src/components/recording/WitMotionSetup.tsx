import { useEffect, useState } from "react";
import { Button } from "@/components/ui/button";
import type { StudioApi } from "./OpticalCalibrationControls";

const root = "/mocopi-recording/tracking/imu/witmotion";
const input = "min-w-0 rounded border bg-background px-2 py-1 text-sm";

type Device = { name: string; address: string; rssi?: number | null };
type Settings = { addresses?: Record<string, string>; rate_hz?: number; configure_rate?: boolean };
type TestSideResult = { connected?: boolean; received?: number; hz?: number; error?: string | null };
type TestReport = { sides?: Record<string, TestSideResult>; clock_source?: string };

export default function WitMotionSetup({
  api,
  bleakAvailable = true,
  onSaved,
}: {
  api: StudioApi;
  bleakAvailable?: boolean;
  onSaved?: (addresses: Record<string, string>) => void;
}) {
  const [devices, setDevices] = useState<Device[]>([]);
  const [addresses, setAddresses] = useState<Record<string, string>>({ left: "", right: "" });
  const [rateHz, setRateHz] = useState(100);
  const [configureRate, setConfigureRate] = useState(false);
  const [busy, setBusy] = useState(false);
  const [status, setStatus] = useState("");
  const [error, setError] = useState("");
  const [report, setReport] = useState<TestReport | null>(null);

  useEffect(() => {
    let active = true;
    void api<Settings | undefined>(root + "/settings")
      .then(saved => {
        if (!active || !saved) return;
        setAddresses({ left: saved.addresses?.left ?? "", right: saved.addresses?.right ?? "" });
        if (typeof saved.rate_hz === "number") setRateHz(saved.rate_hz);
        if (typeof saved.configure_rate === "boolean") setConfigureRate(saved.configure_rate);
      })
      .catch(() => {});
    return () => {
      active = false;
    };
  }, [api]);

  async function run(action: () => Promise<void>) {
    setBusy(true);
    setError("");
    setStatus("");
    try {
      await action();
    } catch (e) {
      setError((e as Error).message);
    } finally {
      setBusy(false);
    }
  }

  async function scan() {
    const res = await api<{ devices: Device[] }>(root + "/scan", {});
    const found = res?.devices ?? [];
    setDevices(found);
    setStatus(
      found.length > 0
        ? `${found.length} 台の WT901BLECL を検出しました。下のプルダウンから左・右へ割り当ててください。`
        : "WT901BLECL が 0 台でした。センサーの青/赤 LED 点滅・PC の Bluetooth ON・スマホアプリ切断を確認して再試行してください。",
    );
  }

  async function save() {
    const cleaned = Object.fromEntries(
      Object.entries(addresses)
        .map(([side, addr]) => [side, addr.trim()])
        .filter(([, addr]) => Boolean(addr)),
    );
    await api(root + "/settings", { addresses: cleaned, rate_hz: rateHz, configure_rate: configureRate });
    setStatus("左右の BLE アドレスを保存しました。続けて「同時受信をテスト」を押してください。");
    onSaved?.(cleaned);
  }

  async function test() {
    const res = await api<TestReport>(root + "/test", {});
    setReport(res);
    setStatus("WT901BLECL の同時 BLE 受信テストを完了しました。");
  }

  const options = Array.from(
    new Set([...devices.map(d => d.address), ...Object.values(addresses).filter(Boolean)]),
  );

  return (
    <section className="space-y-3 rounded border p-3 text-sm">
      <div className="flex flex-wrap items-center justify-between gap-2">
        <h3 className="font-semibold">WT901BLECL 5.0 BLE センサー接続・左右割り当て</h3>
        <span className="text-xs text-muted-foreground">
          現在保存済み: 左 {addresses.left || "未設定"} / 右 {addresses.right || "未設定"}
        </span>
      </div>

      {!bleakAvailable && (
        <p role="alert" className="rounded border border-amber-500/50 bg-amber-500/10 p-2 text-xs text-amber-300">
          Python 環境に BLE ライブラリ <code>bleak</code> が見当たりません。
          <code>uv pip install bleak==3.1.0</code> 実行後に LeLab サーバーを再起動してください。
        </p>
      )}

      <div className="space-y-1 rounded border bg-muted/20 p-2.5 text-xs text-muted-foreground">
        <p className="font-semibold text-foreground">初めての接続手順（OS Bluetooth 設定でのペアリングは不要です）</p>
        <ol className="list-inside list-decimal space-y-0.5">
          <li>
            <b>準備</b>: PC の Bluetooth を ON にし、スマホ版 WitMotion アプリ等からの BLE 接続はすべて切ってください（同時接続不可）。
          </li>
          <li>
            <b>左手用だけ先に電源 ON</b>: 青/赤 LED が点滅したら <b>「WT901BLECL をスキャン」</b> を押し、出てきたデバイスを <b>左グリッパー</b> に選択。
          </li>
          <li>
            <b>右手用を電源 ON</b>: そのまま再度 <b>「WT901BLECL をスキャン」</b> を押し、新しく増えたデバイスを <b>右グリッパー</b> に選択。
          </li>
          <li>
            <b>保存してテスト</b>: <b>「左右の割り当てを保存」</b> → <b>「同時受信をテスト」</b> を押し、接続OK・50サンプル前後受信できれば準備完了です。
          </li>
        </ol>
      </div>

      <div className="flex flex-wrap gap-2">
        <Button type="button" size="sm" variant="outline" disabled={busy} onClick={() => void run(scan)}>
          {busy ? "通信中…" : "WT901BLECL をスキャン"}
        </Button>
        <Button type="button" size="sm" disabled={busy || (!addresses.left && !addresses.right)} onClick={() => void run(save)}>
          左右の割り当てを保存
        </Button>
        <Button type="button" size="sm" variant="outline" disabled={busy || (!addresses.left && !addresses.right)} onClick={() => void run(test)}>
          同時受信をテスト
        </Button>
      </div>

      <div className="grid gap-2 sm:grid-cols-3">
        {(["left", "right"] as const).map(side => (
          <label key={side} className="grid gap-1 text-xs">
            <span>{side === "left" ? "左グリッパー" : "右グリッパー"} BLE</span>
            <select
              className={input}
              value={addresses[side] ?? ""}
              onChange={e => setAddresses({ ...addresses, [side]: e.target.value })}
            >
              <option value="">未割り当て</option>
              {options.map(address => {
                const dev = devices.find(item => item.address === address);
                return (
                  <option key={address} value={address}>
                    {dev ? `${dev.name} (${address}${dev.rssi != null ? `, ${dev.rssi} dBm` : ""})` : address}
                  </option>
                );
              })}
            </select>
          </label>
        ))}
        <label className="grid gap-1 text-xs">
          <span>送信レート Hz</span>
          <select className={input} value={rateHz} onChange={e => setRateHz(Number(e.target.value))}>
            {[10, 20, 50, 100, 200].map(hz => (
              <option key={hz} value={hz}>
                {hz} Hz
              </option>
            ))}
          </select>
        </label>
      </div>

      <label className="flex items-center gap-2 text-xs">
        <input type="checkbox" checked={configureRate} onChange={e => setConfigureRate(e.target.checked)} />
        接続時にセンサー側の送信レートへ書き込む（通常は OFF のままで構いません）
      </label>

      {status && <p role="status" className="text-xs text-emerald-400">{status}</p>}
      {error && <p role="alert" className="text-xs text-destructive">{error}</p>}
      {report && (
        <div className="space-y-1 rounded border bg-muted/20 p-2 text-xs">
          {report.sides && (
            <div className="flex flex-wrap gap-3">
              {Object.entries(report.sides).map(([side, row]) => (
                <span key={side}>
                  <b>{side === "left" ? "左" : "右"}</b>: {row.received ?? 0} サンプル
                  {row.hz != null ? ` (${row.hz.toFixed(1)} Hz)` : ""}
                  {row.error ? ` · エラー: ${row.error}` : ""}
                </span>
              ))}
            </div>
          )}
          <pre className="max-h-32 overflow-auto text-[11px] text-muted-foreground">{JSON.stringify(report, null, 2)}</pre>
        </div>
      )}
    </section>
  );
}
