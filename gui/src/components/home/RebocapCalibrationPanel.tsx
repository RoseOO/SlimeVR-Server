import { useEffect, useState } from 'react';
import { Typography } from '@/components/commons/Typography';

type CalibLast = {
  type: string;
  ok: boolean;
  message?: string;
  nodesOk?: number;
  nodesTotal?: number;
  failedNodes?: number[];
};

type CalibStatus = {
  active: {
    type: string;
    node: number;
    remainingSec: number;
    samples: number;
  } | null;
  last: Record<string, CalibLast>;
};

type RebocapNodeStatus = {
  magMagnitudeUT?: number;
  magLevel?: 'green' | 'yellow' | 'red';
  magAverageUT?: number;
  connected?: boolean;
  firmware?: number;
};

type RebocapReceiver = {
  firmware?: number;
  hostCfg?: number;
  recordWord?: string;
  rfVector?: string;
  lastSeenMs?: number;
  banks?: Record<string, { validity: number; slots: number[] }>;
};

type RebocapNodeIdStatus = {
  busy?: boolean;
  restoring?: boolean;
  remaining?: number;
  restoreMessage?: string;
  result?: { ok: boolean; message: string } | null;
};

type RebocapChannelInfo = {
  channel: number;
  name: string;
  rfVector: string;
  channels: { index: number; name: string; rfVector: string }[];
};

const NODE_LABELS: Record<number, string> = {
  0: 'Waist',
  1: 'Left Upper Leg',
  2: 'Right Upper Leg',
  3: 'Left Lower Leg',
  4: 'Right Lower Leg',
  5: 'Left Foot',
  6: 'Right Foot',
  7: 'Chest',
  8: 'Head',
  9: 'Left Upper Arm',
  10: 'Right Upper Arm',
  11: 'Left Lower Arm',
  12: 'Right Lower Arm',
  13: 'Left Hand',
  14: 'Right Hand',
};

const MAG_COLORS: Record<string, string> = {
  green: '#4ade80',
  yellow: '#facc15',
  red: '#f87171',
};

/**
 * Home-screen panel for running Rebocap sensor calibration on ALL connected
 * Rebocap trackers at once (gyro zero-bias and magnetometer ellipsoid fit).
 */
export function RebocapCalibrationPanel() {
  const [status, setStatus] = useState<CalibStatus | null>(null);
  const [nodeStatus, setNodeStatus] = useState<Record<
    string,
    RebocapNodeStatus
  > | null>(null);
  const [receiver, setReceiver] = useState<RebocapReceiver | null>(null);
  const [nodeIdStatus, setNodeIdStatus] =
    useState<RebocapNodeIdStatus | null>(null);
  const [channelInfo, setChannelInfo] = useState<RebocapChannelInfo | null>(
    null
  );
  const [msg, setMsg] = useState('');
  const [rfPower, setRfPower] = useState('10');
  const [confirmOffAll, setConfirmOffAll] = useState(false);

  useEffect(() => {
    let cancelled = false;
    const load = () => {
      fetch('http://127.0.0.1:21111/rebocap/calibration')
        .then((r) => (r.ok ? r.json() : null))
        .then((data) => {
          if (!cancelled && data) setStatus(data);
        })
        .catch(() => undefined);
      fetch('http://127.0.0.1:21111/rebocap/status')
        .then((r) => (r.ok ? r.json() : null))
        .then((data) => {
          if (!cancelled && data) setNodeStatus(data);
        })
        .catch(() => undefined);
      fetch('http://127.0.0.1:21111/rebocap/receiver')
        .then((r) => (r.ok ? r.json() : null))
        .then((data) => {
          if (!cancelled && data) setReceiver(data);
        })
        .catch(() => undefined);
      fetch('http://127.0.0.1:21111/rebocap/nodeid')
        .then((r) => (r.ok ? r.json() : null))
        .then((data) => {
          if (!cancelled && data) setNodeIdStatus(data);
        })
        .catch(() => undefined);
      fetch('http://127.0.0.1:21111/rebocap/channel')
        .then((r) => (r.ok ? r.json() : null))
        .then((data) => {
          if (!cancelled && data) setChannelInfo(data);
        })
        .catch(() => undefined);
    };
    load();
    const timer = setInterval(load, 1000);
    return () => {
      cancelled = true;
      clearInterval(timer);
    };
  }, []);

  const start = (type: 'gyro' | 'mag') => {
    const seconds = type === 'gyro' ? 8 : 25;
    setMsg(
      type === 'gyro'
        ? 'Hold all trackers still...'
        : 'Rotate all trackers slowly in every direction...'
    );
    fetch(
      `http://127.0.0.1:21111/rebocap/calibrate?type=${type}&node=-1&seconds=${seconds}`,
      { method: 'POST' }
    )
      .then((r) => r.json())
      .then((d) => {
        if (!d.ok) setMsg(d.error ?? 'Calibration request failed');
      })
      .catch(() => setMsg('Server not reachable'));
  };

  const post = (path: string) => {
    fetch(`http://127.0.0.1:21111${path}`, { method: 'POST' })
      .then((r) => r.json())
      .then((d) => {
        if (!d.ok) setMsg(d.error ?? 'Request failed');
      })
      .catch(() => setMsg('Server not reachable'));
  };

  const sendPowerAll = (action: 'wake' | 'restart' | 'off') => {
    setConfirmOffAll(false);
    setMsg(
      action === 'off'
        ? 'Sending power off to all trackers...'
        : action === 'restart'
        ? 'Restarting all trackers...'
        : 'Sending 0x27 wake heartbeat...'
    );
    post(`/rebocap/power?node=-1&action=${action}`);
  };

  const powerAll = (action: 'wake' | 'restart' | 'off') => {
    if (action === 'off') {
      // Non-blocking inline confirmation instead of window.confirm (which stalls
      // the Electron renderer and drops the GUI WebSocket).
      setConfirmOffAll(true);
      return;
    }
    sendPowerAll(action);
  };

  const active = status?.active ?? null;
  const lastAll = status?.last?.['-1'];

  return (
    <div className="mx-4 my-3 p-4 rounded-lg bg-background-70 flex flex-col gap-3">
      <Typography variant="section-title">
        Rebocap calibration (all trackers)
      </Typography>
      <div className="flex flex-wrap gap-2">
        <button
          type="button"
          disabled={!!active}
          onClick={() => start('gyro')}
          className="bg-background-50 hover:bg-background-40 disabled:opacity-50 px-4 py-2 rounded-md"
        >
          Calibrate gyro (hold still)
        </button>
        <button
          type="button"
          disabled={!!active}
          onClick={() => start('mag')}
          className="bg-background-50 hover:bg-background-40 disabled:opacity-50 px-4 py-2 rounded-md"
        >
          Calibrate magnetometer (rotate)
        </button>
      </div>
      <div className="flex flex-wrap gap-2 items-center">
        <Typography variant="section-title">Power (all trackers):</Typography>
        <button
          type="button"
          title="Send the 0x27 dongle host-presence heartbeat. Trackers switched off with Power off need a physical power-on."
          onClick={() => powerAll('wake')}
          className="bg-background-50 hover:bg-background-40 px-4 py-2 rounded-md"
        >
          Wake heartbeat
        </button>
        <button
          type="button"
          onClick={() => powerAll('restart')}
          className="bg-background-50 hover:bg-background-40 px-4 py-2 rounded-md"
        >
          Restart
        </button>
        <button
          type="button"
          onClick={() => powerAll('off')}
          className="bg-background-50 hover:bg-background-40 px-4 py-2 rounded-md"
        >
          Power off
        </button>
        <button
          type="button"
          title="Reset each tracker's orientation from its current accelerometer + magnetometer readings (hold all trackers still)"
          onClick={() => {
            setMsg('Resetting orientation of all trackers...');
            post('/rebocap/orientation?node=-1');
          }}
          className="bg-background-50 hover:bg-background-40 px-4 py-2 rounded-md"
        >
          Reset orientation (all)
        </button>
        <button
          type="button"
          disabled={!!nodeIdStatus?.busy || !!nodeIdStatus?.restoring}
          title="Move every online tracker back to the node ID it was first seen at (remembered per chip ID)"
          onClick={() => {
            setMsg('Restoring default node IDs...');
            post('/rebocap/restoreids?node=-1');
          }}
          className="bg-background-50 hover:bg-background-40 disabled:opacity-50 px-4 py-2 rounded-md"
        >
          Restore default IDs
        </button>
        {confirmOffAll && (
          <div className="flex flex-wrap items-center gap-2 basis-full">
            <Typography color="secondary">
              Power off ALL trackers? They need a physical button press to turn
              back on.
            </Typography>
            <button
              type="button"
              onClick={() => sendPowerAll('off')}
              className="bg-background-50 hover:bg-background-40 px-4 py-2 rounded-md"
            >
              Confirm power off all
            </button>
            <button
              type="button"
              onClick={() => setConfirmOffAll(false)}
              className="bg-background-50 hover:bg-background-40 px-4 py-2 rounded-md"
            >
              Cancel
            </button>
          </div>
        )}
      </div>
      <div className="flex flex-wrap gap-2 items-center">
        <Typography variant="section-title">RF power (all trackers):</Typography>
        <input
          type="number"
          min={0}
          max={18}
          value={rfPower}
          onChange={(e) => setRfPower(e.target.value)}
          className="w-16 bg-background-60 rounded px-2 py-1"
        />
        <button
          type="button"
          onClick={() => {
            setMsg(`Setting RF power to ${rfPower} on all trackers...`);
            post(`/rebocap/rfpower?node=-1&value=${rfPower}`);
          }}
          className="bg-background-50 hover:bg-background-40 px-4 py-2 rounded-md"
        >
          Apply RF power
        </button>
        <Typography color="secondary">
          (0–18, default 10; wire = 28 − value)
        </Typography>
      </div>
      {nodeStatus && Object.keys(nodeStatus).length > 0 && (
        <div className="flex flex-col gap-1">
          <Typography variant="section-title">
            Magnetic field (µT, relative to active trackers)
          </Typography>
          <div className="flex flex-wrap gap-x-4 gap-y-1">
            {Object.entries(nodeStatus)
              .sort(([a], [b]) => Number(a) - Number(b))
              .map(([id, st]) => {
                const n = Number(id);
                const mag = st.magMagnitudeUT;
                return (
                  <span
                    key={id}
                    style={{
                      color: st.magLevel ? MAG_COLORS[st.magLevel] : undefined,
                    }}
                    title={
                      st.magAverageUT != null
                        ? `Session average: ${st.magAverageUT.toFixed(
                            1
                          )} µT (green ≤10%, yellow ≤25%, red >25% deviation)`
                        : undefined
                    }
                  >
                    Node {n}
                    {NODE_LABELS[n] ? ` (${NODE_LABELS[n]})` : ''}:{' '}
                    {mag != null && st.connected !== false
                      ? `${mag.toFixed(0)} µT`
                      : '–'}
                  </span>
                );
              })}
          </div>
          <Typography color="secondary">
            Relative comparison like the Rebocap app: green = within 10% of the
            active-tracker average, yellow = within 25%, red = more than 25%
            off (check for magnets/metal or run a magnetometer calibration).
          </Typography>
        </div>
      )}
      {receiver && (receiver.firmware || receiver.rfVector) && (
        <div className="flex flex-col gap-1">
          <Typography variant="section-title">
            Receiver (dongle) diagnostics
          </Typography>
          <Typography>
            Firmware: {receiver.firmware ? `v${receiver.firmware}` : '--'} · RF
            vector: {receiver.rfVector || '--'} · record:{' '}
            {receiver.recordWord || '--'}
            {receiver.banks
              ? ` · banks: ${Object.keys(receiver.banks).join(', ')}`
              : ''}
          </Typography>
        </div>
      )}
      {channelInfo && channelInfo.channels?.length > 0 && (
        <div className="flex flex-wrap gap-2 items-center">
          <Typography variant="section-title">
            Communication channel:
          </Typography>
          {channelInfo.channels.map((ch) => (
            <button
              key={ch.index}
              type="button"
              disabled={ch.index === channelInfo.channel}
              title="Switches the dongle and all connected trackers together (trackers first, then the dongle). If trackers are off/asleep only the dongle changes - switch back or use Default channel."
              onClick={() => {
                setMsg(`Switching to ${ch.name} (${ch.rfVector})...`);
                post(`/rebocap/channel?value=${ch.index}`);
              }}
              className="bg-background-50 hover:bg-background-40 disabled:opacity-60 px-4 py-2 rounded-md"
            >
              {ch.name}
              {ch.index === channelInfo.channel ? ' (current)' : ''}
            </button>
          ))}
          <Typography color="secondary">
            current: {channelInfo.name} ({channelInfo.rfVector || '--'})
          </Typography>
        </div>
      )}
      {nodeIdStatus?.restoring && (
        <Typography>
          {nodeIdStatus.restoreMessage} ({nodeIdStatus.remaining} move(s) left)
        </Typography>
      )}
      {active ? (
        <Typography>
          {active.type === 'gyro'
            ? 'Gyro calibration'
            : 'Magnetometer calibration'}{' '}
          {active.node === -1 ? 'for all trackers' : `for node ${active.node}`}{' '}
          running: {active.remainingSec.toFixed(0)}s left, {active.samples}{' '}
          samples
        </Typography>
      ) : lastAll ? (
        <Typography>
          {lastAll.ok ? 'OK: ' : 'Failed: '}
          {lastAll.message}
        </Typography>
      ) : (
        msg && <Typography>{msg}</Typography>
      )}
      {active && msg && <Typography color="secondary">{msg}</Typography>}
    </div>
  );
}
