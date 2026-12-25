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

/**
 * Home-screen panel for running Rebocap sensor calibration on ALL connected
 * Rebocap trackers at once (gyro zero-bias and magnetometer ellipsoid fit).
 */
export function RebocapCalibrationPanel() {
  const [status, setStatus] = useState<CalibStatus | null>(null);
  const [msg, setMsg] = useState('');
  const [rfPower, setRfPower] = useState('10');

  useEffect(() => {
    let cancelled = false;
    const load = () => {
      fetch('http://127.0.0.1:21111/rebocap/calibration')
        .then((r) => (r.ok ? r.json() : null))
        .then((data) => {
          if (!cancelled && data) setStatus(data);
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

  const powerAll = (action: 'wake' | 'restart' | 'off') => {
    if (
      action === 'off' &&
      !window.confirm(
        'Power off ALL Rebocap trackers? Powered-off trackers usually need a physical button press to turn back on.'
      )
    ) {
      return;
    }
    if (
      action === 'restart' &&
      !window.confirm(
        'Restart ALL Rebocap trackers?\n\nOn firmware v19 the restart command can halt trackers like a power-off; a physical button press may be required.'
      )
    ) {
      return;
    }
    setMsg(
      action === 'off'
        ? 'Sending power off to all trackers...'
        : action === 'restart'
        ? 'Restarting all trackers...'
        : 'Waking / activating all trackers...'
    );
    post(`/rebocap/power?node=-1&action=${action}`);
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
          onClick={() => powerAll('wake')}
          className="bg-background-50 hover:bg-background-40 px-4 py-2 rounded-md"
        >
          Wake / activate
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
