import { useLocalization } from '@fluent/react';
import classNames from 'classnames';
import { IPv4 } from 'ip-num';
import { useEffect, useMemo, useState } from 'react';
import { useForm } from 'react-hook-form';
import { useParams } from 'react-router-dom';
import {
  AssignTrackerRequestT,
  BoardType,
  BodyPart,
  ForgetDeviceRequestT,
  ImuType,
  MagnetometerStatus,
  RpcMessage,
  TrackerDataType,
} from 'solarxr-protocol';
import { useDebouncedEffect } from '@/hooks/timeout';
import { useTrackerFromId } from '@/hooks/tracker';
import { useWebsocketAPI } from '@/hooks/websocket-api';
import {
  MountingOrientationDegreesToQuatT,
  QuaternionFromQuatT,
  rotationToQuatMap,
  similarQuaternions,
} from '@/maths/quaternion';
import { ArrowLink } from '@/components/commons/ArrowLink';
import { BodyPartIcon } from '@/components/commons/BodyPartIcon';
import { Button } from '@/components/commons/Button';
import { WarningIcon } from '@/components/commons/icon/WarningIcon';
import { Input } from '@/components/commons/Input';
import { Typography } from '@/components/commons/Typography';
import { MountingSelectionMenu } from '@/components/onboarding/pages/mounting/MountingSelectionMenu';
import { IMUVisualizerWidget } from '@/components/widgets/IMUVisualizerWidget';
import { SingleTrackerBodyAssignmentMenu } from './SingleTrackerBodyAssignmentMenu';
import { TrackerCard } from './TrackerCard';
import { Quaternion } from 'three';
import { useAppContext } from '@/hooks/app';
import { MagnetometerToggleSetting } from '@/components/settings/pages/MagnetometerToggleSetting';
import { useSetAtom } from 'jotai';
import { ignoredTrackersAtom } from '@/store/app-store';
import { checkForUpdate } from '@/hooks/firmware-update';
import { Tooltip } from '@/components/commons/Tooltip';

const rotationsLabels: [Quaternion, string][] = [
  [rotationToQuatMap.BACK, 'tracker-rotation-back'],
  [rotationToQuatMap.FRONT, 'tracker-rotation-front'],
  [rotationToQuatMap.LEFT, 'tracker-rotation-left'],
  [rotationToQuatMap.RIGHT, 'tracker-rotation-right'],
  [rotationToQuatMap.BACK_LEFT, 'tracker-rotation-back_left'],
  [rotationToQuatMap.BACK_RIGHT, 'tracker-rotation-back_right'],
  [rotationToQuatMap.FRONT_LEFT, 'tracker-rotation-front_left'],
  [rotationToQuatMap.FRONT_RIGHT, 'tracker-rotation-front_right'],
];

const isFiniteNumberArray = (
  values: number[] | undefined,
  length: number
): values is number[] =>
  Array.isArray(values) &&
  values.length === length &&
  values.every((v) => typeof v === 'number' && Number.isFinite(v));

// Compact display of a tracker-reported 3x3 calibration matrix.
// `pos` is row-major (9 values); `negDiag` holds the diagonal of the
// negative matrix, whose off-diagonal entries equal the positive matrix.
function RebocapCalMatrix({
  label,
  pos,
  negDiag,
}: {
  label: string;
  pos?: number[];
  negDiag?: number[];
}) {
  const fmt = (v: number) => v.toFixed(4).padStart(9);
  const posGrid = isFiniteNumberArray(pos, 9) ? pos : null;
  const negDiagValues = isFiniteNumberArray(negDiag, 3) ? negDiag : null;
  const grid = [0, 1, 2]
    .map((row) =>
      [0, 1, 2]
        .map((col) => (posGrid ? fmt(posGrid[row * 3 + col]) : '       --'))
        .join(' ')
    )
    .join('\n');
  const negDiagText = negDiagValues
    ? negDiagValues.map((v) => v.toFixed(4)).join(', ')
    : '--';

  return (
    <div className="flex flex-col gap-0.5">
      <div className="text-xs font-semibold">{label}</div>
      <pre className="font-mono text-xs leading-tight whitespace-pre overflow-x-auto">
        {grid}
      </pre>
      <div className="font-mono text-xs whitespace-pre-wrap break-words">
        <span className="opacity-70">neg diag: </span>
        {negDiagText}
      </div>
    </div>
  );
}

export function TrackerSettingsPage() {
  const { l10n } = useLocalization();

  const { sendRPCPacket } = useWebsocketAPI();
  const [selectRotation, setSelectRotation] = useState<boolean>(false);
  const [selectBodypart, setSelectBodypart] = useState<boolean>(false);
  const { trackernum, deviceid } = useParams<{
    trackernum: string;
    deviceid: string;
  }>();
  const { control, watch, reset, handleSubmit } = useForm<{
    trackerName: string | null;
  }>({
    defaultValues: {
      trackerName: null,
    },
    reValidateMode: 'onSubmit',
  });
  const setIgnoredTracker = useSetAtom(ignoredTrackersAtom);
  const { trackerName } = watch();

  const tracker = useTrackerFromId(trackernum, deviceid);

  const onDirectionSelected = (mountingOrientationDegrees: Quaternion) => {
    if (!tracker) return;

    const assignreq = new AssignTrackerRequestT();

    assignreq.mountingOrientation = MountingOrientationDegreesToQuatT(
      mountingOrientationDegrees
    );
    assignreq.bodyPosition = tracker?.tracker.info?.bodyPart || BodyPart.NONE;
    assignreq.trackerId = tracker?.tracker.trackerId;
    assignreq.allowDriftCompensation = false;
    sendRPCPacket(RpcMessage.AssignTrackerRequest, assignreq);
    setSelectRotation(false);
  };

  const onRoleSelected = (role: BodyPart) => {
    if (!tracker) return;

    const assignreq = new AssignTrackerRequestT();
    assignreq.bodyPosition = role;
    assignreq.trackerId = tracker?.tracker.trackerId;
    assignreq.allowDriftCompensation = false;
    sendRPCPacket(RpcMessage.AssignTrackerRequest, assignreq);
    setSelectBodypart(false);
  };

  const currRotation = useMemo(() => {
    return QuaternionFromQuatT(tracker?.tracker.info?.mountingOrientation);
  }, [tracker?.tracker.info?.mountingOrientation]);

  const updateTrackerSettings = () => {
    if (!tracker) return;
    if (trackerName == tracker.tracker.info?.customName) return;
    const assignreq = new AssignTrackerRequestT();
    assignreq.bodyPosition = tracker?.tracker.info?.bodyPart || BodyPart.NONE;
    assignreq.mountingOrientation = currRotation
      ? MountingOrientationDegreesToQuatT(currRotation)
      : null;

    assignreq.displayName = trackerName ?? null;
    assignreq.trackerId = tracker?.tracker.trackerId;
    assignreq.allowDriftCompensation = false;
    sendRPCPacket(RpcMessage.AssignTrackerRequest, assignreq);
  };

  const onSettingsSubmit = () => {
    updateTrackerSettings();
  };

  useDebouncedEffect(() => updateTrackerSettings(), [trackerName], 1000);

  useEffect(() => {
    reset({
      trackerName: tracker?.tracker.info?.customName as string | null,
    });
  }, []);

  const boardType = useMemo(() => {
    if (tracker?.device?.hardwareInfo?.officialBoardType) {
      return l10n.getString(
        'board_type-' +
          BoardType[
            tracker?.device?.hardwareInfo?.officialBoardType ??
              BoardType.UNKNOWN
          ]
      );
    } else if (tracker?.device?.hardwareInfo?.boardType) {
      return tracker?.device?.hardwareInfo?.boardType;
    } else {
      return '--';
    }
  }, [
    tracker?.device?.hardwareInfo?.officialBoardType,
    tracker?.device?.hardwareInfo?.boardType,
    l10n,
  ]);

  const macAddress = useMemo(() => {
    if (
      /(?:[a-zA-Z\d]{2}:){5}[a-zA-Z\d]{2}/.test(
        (tracker?.device?.hardwareInfo?.hardwareIdentifier as string | null) ??
          ''
      )
    ) {
      return tracker?.device?.hardwareInfo?.hardwareIdentifier as string;
    }
    return null;
  }, [tracker?.device?.hardwareInfo?.hardwareIdentifier]);

  const { currentFirmwareRelease } = useAppContext();

  const needUpdate =
    currentFirmwareRelease &&
    tracker?.device?.hardwareInfo &&
    checkForUpdate(currentFirmwareRelease, tracker?.device);
  const updateUnavailable = needUpdate === null;

  // Native Rebocap trackers expose their LED colour through a small local HTTP
  // control API (http://127.0.0.1:21111/rebocap/rgb) provided by SlimeVR Server.
  const rebocapNode = useMemo(() => {
    const hwId = tracker?.device?.hardwareInfo?.hardwareIdentifier as
      | string
      | undefined;
    if (!hwId || !hwId.startsWith('rebocap:')) return null;
    // Kotlin formats the identifier as "rebocap:%02X" (hex node number).
    const n = parseInt(hwId.slice('rebocap:'.length), 16);
    return Number.isFinite(n) && n >= 0 && n <= 14 ? n : null;
  }, [tracker?.device?.hardwareInfo?.hardwareIdentifier]);

  const [rebocapColor, setRebocapColor] = useState('#00ff00');
  useEffect(() => {
    if (rebocapNode === null) return undefined;
    let cancelled = false;
    fetch('http://127.0.0.1:21111/rebocap/rgb')
      .then((r) => (r.ok ? r.json() : null))
      .then((data) => {
        if (cancelled || !data) return;
        const c = data[String(rebocapNode)];
        if (Array.isArray(c) && c.length >= 3) {
          setRebocapColor(
            '#' +
              c
                .slice(0, 3)
                .map((v: number) =>
                  Math.max(0, Math.min(255, v)).toString(16).padStart(2, '0')
                )
                .join('')
          );
        }
      })
      .catch(() => undefined);
    return () => {
      cancelled = true;
    };
  }, [rebocapNode]);

  const applyRebocapColor = () => {
    if (rebocapNode === null) return;
    const m = /^#?([0-9a-f]{2})([0-9a-f]{2})([0-9a-f]{2})$/i.exec(rebocapColor);
    if (!m) return;
    const r = parseInt(m[1], 16);
    const g = parseInt(m[2], 16);
    const b = parseInt(m[3], 16);
    fetch(
      `http://127.0.0.1:21111/rebocap/rgb?node=${rebocapNode}&r=${r}&g=${g}&b=${b}`,
      { method: 'POST' }
    ).catch(() => undefined);
  };

  const identifyRebocap = () => {
    if (rebocapNode === null) return;
    fetch(
      `http://127.0.0.1:21111/rebocap/identify?node=${rebocapNode}&seconds=8`,
      { method: 'POST' }
    ).catch(() => undefined);
  };

  const [rebocapStatus, setRebocapStatus] = useState<{
    magMagnitudeUT?: number;
    magLevel?: 'green' | 'yellow' | 'red';
    magAverageUT?: number;
    magUT?: number[];
    accOffset?: number[];
    gyroOffset?: number[];
    magOffset?: number[];
    magScale?: number;
    accTransPos?: number[];
    gyroTransPos?: number[];
    magTransPos?: number[];
    accTransNegDiag?: number[];
    gyroTransNegDiag?: number[];
    magTransNegDiag?: number[];
    magRaw?: number[];
    gyroRaw?: number[];
    rgbReported?: number[];
    quat?: number[];
    accelTotalG?: number;
    linAccelG?: number;
    peakAccelG?: number;
    frames?: number;
    lastSeenMs?: number;
    firmware?: number;
    batteryPct?: number;
    batteryVoltageV?: number;
    batteryRawMv?: number;
    defaultId?: number;
    mergeStatus?: number;
    statusFlags?: number;
    freqOffset?: number;
    statusCounter?: number;
    uptimeSec?: number;
    frameIntervalMs?: number;
    statusGyro?: number[];
    flashError?: boolean;
    hardwareCheck?: number;
    registerCheck?: boolean;
    hwByte?: number;
    tailMarker?: number;
    rssiDbm?: number;
    receiverRssiDbm?: number;
    chipId?: string;
  } | null>(null);

  const [rebocapNodeId, setRebocapNodeId] = useState<{
    busy: boolean;
    restoring?: boolean;
    remaining?: number;
    restoreMessage?: string;
    oldId?: number;
    newId?: number;
    sweepX?: number;
    phase?: string;
    message?: string;
    result?: {
      oldId: number;
      newId: number;
      ok: boolean;
      sweepX: number;
      message: string;
    } | null;
  } | null>(null);
  const [newNodeId, setNewNodeId] = useState('');
  const [pendingNodeId, setPendingNodeId] = useState<number | null>(null);
  const [confirmPowerOff, setConfirmPowerOff] = useState(false);

  useEffect(() => {
    if (rebocapNode === null) return undefined;
    let cancelled = false;
    const load = () => {
      fetch('http://127.0.0.1:21111/rebocap/nodeid')
        .then((r) => (r.ok ? r.json() : null))
        .then((data) => {
          if (!cancelled && data) setRebocapNodeId(data);
        })
        .catch(() => undefined);
    };
    load();
    const timer = setInterval(load, 1000);
    return () => {
      cancelled = true;
      clearInterval(timer);
    };
  }, [rebocapNode]);

  const changeRebocapNodeId = () => {
    if (rebocapNode === null) return;
    const n = parseInt(newNodeId, 10);
    if (!Number.isFinite(n) || n < 0 || n > 14) {
      setRebocapCalibMsg('Enter a new node ID between 0 and 14');
      return;
    }
    if (n === rebocapNode) {
      setRebocapCalibMsg('That is already this tracker node ID');
      return;
    }
    // Non-blocking inline confirmation: window.confirm blocks the Electron renderer
    // long enough to drop the GUI WebSocket and trigger a false "crashed" warning.
    setPendingNodeId(n);
  };

  const confirmRebocapNodeId = () => {
    if (rebocapNode === null || pendingNodeId === null) return;
    const n = pendingNodeId;
    setPendingNodeId(null);
    fetch(`http://127.0.0.1:21111/rebocap/nodeid?node=${rebocapNode}&new=${n}`, {
      method: 'POST',
    })
      .then((r) => r.json())
      .then((d) => {
        if (!d.ok) setRebocapCalibMsg(d.error ?? 'Node ID change failed to start');
      })
      .catch(() => setRebocapCalibMsg('Server not reachable'));
  };

  const [rebocapCalib, setRebocapCalib] = useState<{
    active: {
      type: string;
      node: number;
      remainingSec: number;
      samples: number;
    } | null;
    last: Record<
      string,
      { type: string; ok: boolean; message?: string; samples?: number }
    >;
  } | null>(null);
  const [rebocapCalibMsg, setRebocapCalibMsg] = useState('');

  useEffect(() => {
    if (rebocapNode === null) return undefined;
    let cancelled = false;
    const load = () => {
      fetch('http://127.0.0.1:21111/rebocap/calibration')
        .then((r) => (r.ok ? r.json() : null))
        .then((data) => {
          if (!cancelled && data) setRebocapCalib(data);
        })
        .catch(() => undefined);
    };
    load();
    const timer = setInterval(load, 1000);
    return () => {
      cancelled = true;
      clearInterval(timer);
    };
  }, [rebocapNode]);

  const [rebocapAhrsMode, setRebocapAhrsMode] = useState('4');
  const [rebocapLegacy, setRebocapLegacy] = useState(false);
  const [rebocapAntiMag, setRebocapAntiMag] = useState('12');
  const [rebocapRfPower, setRebocapRfPower] = useState('10');

  const postRebocap = (path: string) => {
    fetch(`http://127.0.0.1:21111${path}`, { method: 'POST' })
      .then((r) => r.json())
      .then((d) => {
        if (!d.ok) setRebocapCalibMsg(d.error ?? 'Request failed');
      })
      .catch(() => setRebocapCalibMsg('Server not reachable'));
  };

  const sendRebocapPower = (action: 'wake' | 'restart' | 'off') => {
    if (rebocapNode === null) return;
    postRebocap(`/rebocap/power?node=${rebocapNode}&action=${action}`);
  };

  const rebocapPower = (action: 'wake' | 'restart' | 'off') => {
    if (rebocapNode === null) return;
    if (action === 'off') {
      // Non-blocking inline confirmation (see node-ID note above).
      setConfirmPowerOff(true);
      return;
    }
    setConfirmPowerOff(false);
    sendRebocapPower(action);
  };

  const startRebocapCalib = (type: 'gyro' | 'mag') => {
    if (rebocapNode === null) return;
    const seconds = type === 'gyro' ? 6 : 20;
    setRebocapCalibMsg(
      type === 'gyro'
        ? 'Hold the tracker still...'
        : 'Rotate the tracker slowly in all directions...'
    );
    fetch(
      `http://127.0.0.1:21111/rebocap/calibrate?type=${type}&node=${rebocapNode}&seconds=${seconds}`,
      { method: 'POST' }
    )
      .then((r) => r.json())
      .then((d) => {
        if (!d.ok) setRebocapCalibMsg(d.error ?? 'Calibration request failed');
      })
      .catch(() => setRebocapCalibMsg('Server not reachable'));
  };

  useEffect(() => {
    if (rebocapNode === null) return undefined;
    let cancelled = false;
    const load = () => {
      fetch('http://127.0.0.1:21111/rebocap/status')
        .then((r) => (r.ok ? r.json() : null))
        .then((data) => {
          if (cancelled || !data) return;
          setRebocapStatus(data[String(rebocapNode)] ?? null);
        })
        .catch(() => undefined);
    };
    load();
    const timer = setInterval(load, 1500);
    return () => {
      cancelled = true;
      clearInterval(timer);
    };
  }, [rebocapNode]);

  return (
    <form
      className="h-full overflow-y-auto"
      onSubmit={handleSubmit(onSettingsSubmit)}
    >
      <SingleTrackerBodyAssignmentMenu
        isOpen={selectBodypart}
        onClose={() => setSelectBodypart(false)}
        onRoleSelected={onRoleSelected}
      />
      <MountingSelectionMenu
        bodyPart={tracker?.tracker.info?.bodyPart}
        currRotation={currRotation}
        isOpen={selectRotation}
        onClose={() => setSelectRotation(false)}
        onDirectionSelected={onDirectionSelected}
      />
      <div className="flex gap-2 max-md:flex-wrap md:flex-row xs:flex-col mobile:flex-col">
        <div className="flex flex-col w-full md:max-w-xs gap-2">
          {tracker && (
            <TrackerCard
              bg="bg-background-70"
              device={tracker?.device}
              tracker={tracker?.tracker}
              shakeHighlight={false}
            />
          )}
          {tracker?.device?.hardwareInfo?.hardwareIdentifier != 'Unknown' && (
            <div className="flex flex-col bg-background-70 p-3 rounded-lg gap-2">
              <Typography
                variant="section-title"
                id="tracker-settings-update-title"
              >
                Firmware version
              </Typography>
              <div className="flex gap-2 flex-col">
                <div className="flex justify-between gap-2">
                  <Typography id="tracker-settings-build-date" />
                  <Typography
                    whitespace="whitespace-pre-wrap"
                    textAlign="text-end"
                  >
                    {tracker?.device?.hardwareInfo?.firmwareDate || '--'}
                  </Typography>
                </div>
                <div className="flex justify-between gap-2">
                  <Typography id="tracker-settings-current-version" />
                  <Typography
                    whitespace="whitespace-pre-wrap"
                    textAlign="text-end"
                  >
                    {tracker?.device?.hardwareInfo?.firmwareVersion
                      ? `v${tracker?.device?.hardwareInfo?.firmwareVersion}`
                      : '--'}
                  </Typography>
                </div>
                {!!tracker?.device?.hardwareInfo?.officialBoardType && (
                  <div className="flex justify-between gap-2">
                    <Typography id="tracker-settings-latest-version" />
                    {!updateUnavailable && (
                      <>
                        {currentFirmwareRelease && (
                          <Typography
                            color={
                              needUpdate === 'updated'
                                ? undefined
                                : 'text-accent-background-10'
                            }
                            textAlign="text-end"
                            whitespace="whitespace-pre-wrap"
                          >
                            {currentFirmwareRelease.name}
                          </Typography>
                        )}
                      </>
                    )}
                    {updateUnavailable && (
                      <Typography id="tracker-settings-update-unavailable-v2">
                        No releases found
                      </Typography>
                    )}
                  </div>
                )}
              </div>
              {!updateUnavailable && (
                <Tooltip
                  preferedDirection="top"
                  disabled={
                    needUpdate === 'can-update' || needUpdate === 'updated'
                  }
                  content={
                    <>
                      {needUpdate === 'unavailable' && (
                        <Typography id="tracker-settings-update-incompatible" />
                      )}
                      {needUpdate === 'blocked' && (
                        // This happens only if no update is available and or the user is not in the current stagged
                        <Typography id="tracker-settings-update-blocked" />
                      )}
                      {needUpdate === 'low-battery' &&
                        currentFirmwareRelease && (
                          <Typography id="tracker-settings-update-low-battery" />
                        )}
                    </>
                  }
                >
                  <Button
                    variant={
                      needUpdate === 'can-update' ? 'primary' : 'secondary'
                    }
                    disabled={needUpdate !== 'can-update'}
                    to="/firmware-update"
                    id={
                      needUpdate === 'updated'
                        ? 'tracker-settings-update-up_to_date'
                        : 'tracker-settings-update'
                    }
                  />
                </Tooltip>
              )}
            </div>
          )}

          {rebocapNode !== null && (
            <div className="flex flex-col bg-background-70 p-3 rounded-lg gap-3">
              <Typography variant="section-title">Rebocap</Typography>

              {/* LED colour + identify */}
              <div className="flex flex-wrap items-center gap-2">
                <input
                  type="color"
                  value={rebocapColor}
                  onChange={(e) => setRebocapColor(e.target.value)}
                  className="h-8 w-12 cursor-pointer rounded border-0 bg-transparent p-0"
                  title="LED colour"
                />
                <Typography>{rebocapColor.toUpperCase()}</Typography>
                <button
                  type="button"
                  onClick={identifyRebocap}
                  className="bg-background-50 hover:bg-background-40 px-2 py-1 rounded-md text-sm"
                >
                  Identify
                </button>
                <button
                  type="button"
                  onClick={applyRebocapColor}
                  className="bg-background-50 hover:bg-background-40 px-2 py-1 rounded-md text-sm"
                >
                  Apply LED
                </button>
              </div>

              {/* Key status */}
              {rebocapStatus && (
                <div className="grid grid-cols-2 gap-x-3 gap-y-1">
                  <div className="flex justify-between gap-2">
                    <Typography>Mag</Typography>
                    <Typography>
                      {rebocapStatus.magMagnitudeUT != null ? (
                        <span
                          style={{
                            color:
                              rebocapStatus.magLevel === 'green'
                                ? '#4ade80'
                                : rebocapStatus.magLevel === 'yellow'
                                ? '#facc15'
                                : rebocapStatus.magLevel === 'red'
                                ? '#f87171'
                                : undefined,
                          }}
                          title={
                            rebocapStatus.magAverageUT != null
                              ? `Average across active Rebocap trackers: ${rebocapStatus.magAverageUT.toFixed(
                                  1
                                )} µT (green ≤10%, yellow ≤25%, red >25% deviation)`
                              : undefined
                          }
                        >
                          {`${rebocapStatus.magMagnitudeUT.toFixed(1)} µT`}
                        </span>
                      ) : (
                        '--'
                      )}
                    </Typography>
                  </div>
                  <div className="flex justify-between gap-2">
                    <Typography>Battery</Typography>
                    <Typography>
                      {rebocapStatus.batteryPct != null
                        ? `${rebocapStatus.batteryPct.toFixed(0)}%${
                            rebocapStatus.batteryVoltageV != null
                              ? ` (${rebocapStatus.batteryVoltageV.toFixed(2)} V)`
                              : ''
                          }`
                        : '--'}
                    </Typography>
                  </div>
                  <div className="flex justify-between gap-2">
                    <Typography>RSSI (tracker)</Typography>
                    <Typography>
                      {rebocapStatus.rssiDbm != null
                        ? `${rebocapStatus.rssiDbm} dBm`
                        : '--'}
                    </Typography>
                  </div>
                  <div className="flex justify-between gap-2">
                    <Typography>Firmware</Typography>
                    <Typography>
                      {rebocapStatus.firmware != null
                        ? `v${rebocapStatus.firmware}`
                        : '--'}
                    </Typography>
                  </div>
                </div>
              )}

              {/* Power + orientation */}
              <div className="flex flex-wrap gap-1.5 items-center pt-2 border-t border-background-50">
                <Typography>Power:</Typography>
                <button
                  type="button"
                  title="Send the 0x27 dongle host-presence heartbeat. Trackers switched off with Power off need a physical power-on."
                  onClick={() => rebocapPower('wake')}
                  className="bg-background-50 hover:bg-background-40 px-2 py-1 rounded-md text-sm"
                >
                  Wake heartbeat
                </button>
                <button
                  type="button"
                  onClick={() => rebocapPower('restart')}
                  className="bg-background-50 hover:bg-background-40 px-2 py-1 rounded-md text-sm"
                >
                  Restart
                </button>
                <button
                  type="button"
                  onClick={() => rebocapPower('off')}
                  className="bg-background-50 hover:bg-background-40 px-2 py-1 rounded-md text-sm"
                >
                  Off
                </button>
                <button
                  type="button"
                  title="Re-seed the tracker's orientation from its current accelerometer and magnetometer readings (RAM-only; hold the tracker still)"
                  onClick={() =>
                    postRebocap(`/rebocap/orientation?node=${rebocapNode}`)
                  }
                  className="bg-background-50 hover:bg-background-40 px-2 py-1 rounded-md text-sm"
                >
                  Reset orientation
                </button>
                {confirmPowerOff && (
                  <div className="flex flex-wrap items-center gap-2 mt-1">
                    <Typography color="secondary">
                      Power off this tracker? It needs a physical button press to
                      turn back on.
                    </Typography>
                    <button
                      type="button"
                      onClick={() => {
                        setConfirmPowerOff(false);
                        sendRebocapPower('off');
                      }}
                      className="bg-background-50 hover:bg-background-40 px-2 py-1 rounded-md text-sm"
                    >
                      Confirm power off
                    </button>
                    <button
                      type="button"
                      onClick={() => setConfirmPowerOff(false)}
                      className="bg-background-50 hover:bg-background-40 px-2 py-1 rounded-md text-sm"
                    >
                      Cancel
                    </button>
                  </div>
                )}
              </div>

              {/* Diagnostics */}
              {rebocapStatus && (
                <details className="border-t border-background-50 pt-2">
                  <summary className="cursor-pointer select-none text-sm opacity-80">
                    Live data &amp; diagnostics
                  </summary>
                  <div className="flex flex-col gap-1 pt-2">
                    <div className="flex justify-between gap-2">
                      <Typography>Mag x, y, z</Typography>
                      <Typography>
                        {rebocapStatus.magUT
                          ? `${rebocapStatus.magUT
                              .map((v) => v.toFixed(1))
                              .join(', ')} µT`
                          : '--'}
                      </Typography>
                    </div>
                    <div className="flex justify-between gap-2">
                      <Typography>Chip ID</Typography>
                      <Typography>
                        <span className="break-all">
                          {rebocapStatus.chipId ?? '--'}
                        </span>
                      </Typography>
                    </div>
                    <div className="flex justify-between gap-2">
                      <Typography>MCU</Typography>
                      <Typography>Telink TLSR9218 (B91, RISC-V)</Typography>
                    </div>
                    <div className="flex justify-between gap-2">
                      <Typography>IMU</Typography>
                      <Typography>ST LSM6DSR-family (WHO_AM_I 0x6B)</Typography>
                    </div>
                    <div className="flex justify-between gap-2">
                      <Typography>Magnetometer</Typography>
                      <Typography>
                        LIS2MDL/IIS2MDC (0xA1) or MMC3680KJ/3630KJ (0xA2)
                      </Typography>
                    </div>
                    <div className="flex justify-between gap-2">
                      <Typography>Quat (w, x, y, z)</Typography>
                      <Typography>
                        {rebocapStatus.quat
                          ? rebocapStatus.quat.map((v) => v.toFixed(3)).join(', ')
                          : '--'}
                      </Typography>
                    </div>
                    <div className="flex justify-between gap-2">
                      <Typography>Accel total / linear / peak (g)</Typography>
                      <Typography>
                        {rebocapStatus.accelTotalG != null
                          ? `${rebocapStatus.accelTotalG.toFixed(2)} / ${(
                              rebocapStatus.linAccelG ?? 0
                            ).toFixed(2)} / ${(
                              rebocapStatus.peakAccelG ?? 0
                            ).toFixed(2)}`
                          : '--'}
                      </Typography>
                    </div>
                    <div className="flex justify-between gap-2">
                      <Typography>Gyro raw (x, y, z)</Typography>
                      <Typography>
                        {rebocapStatus.gyroRaw
                          ? rebocapStatus.gyroRaw.join(', ')
                          : '--'}
                      </Typography>
                    </div>
                    <div className="flex justify-between gap-2">
                      <Typography>Mag raw (x, y, z)</Typography>
                      <Typography>
                        {rebocapStatus.magRaw
                          ? rebocapStatus.magRaw.join(', ')
                          : '--'}
                      </Typography>
                    </div>
                    <div className="flex justify-between gap-2">
                      <Typography>Mag cal offset / scale (tracker)</Typography>
                      <Typography>
                        {rebocapStatus.magOffset
                          ? `${rebocapStatus.magOffset
                              .map((v) => v.toFixed(2))
                              .join(', ')}${
                              rebocapStatus.magScale != null
                                ? ` / ×${rebocapStatus.magScale.toFixed(4)}`
                                : ''
                            }`
                          : '--'}
                      </Typography>
                    </div>
                    <div className="flex justify-between gap-2">
                      <Typography>Acc cal offset (tracker)</Typography>
                      <Typography>
                        {rebocapStatus.accOffset
                          ? rebocapStatus.accOffset
                              .map((v) => v.toFixed(3))
                              .join(', ')
                          : '--'}
                      </Typography>
                    </div>
                    <div className="flex justify-between gap-2">
                      <Typography>Gyro cal offset (tracker)</Typography>
                      <Typography>
                        {rebocapStatus.gyroOffset
                          ? rebocapStatus.gyroOffset
                              .map((v) => v.toFixed(3))
                              .join(', ')
                          : '--'}
                      </Typography>
                    </div>
                    <div className="flex flex-col gap-1 rounded-md bg-background-50/40 p-2 mt-1">
                      <div className="text-xs font-semibold">
                        Calibration matrices (tracker)
                      </div>
                      <div className="text-[11px] opacity-70 leading-snug">
                        Positive 3×3 matrix (row-major) and negative-matrix
                        diagonal. Negative off-diagonals equal the positive
                        matrix.
                      </div>
                      <div className="flex flex-col gap-1.5 pt-0.5">
                        <RebocapCalMatrix
                          label="Acc"
                          pos={rebocapStatus.accTransPos}
                          negDiag={rebocapStatus.accTransNegDiag}
                        />
                        <RebocapCalMatrix
                          label="Gyro"
                          pos={rebocapStatus.gyroTransPos}
                          negDiag={rebocapStatus.gyroTransNegDiag}
                        />
                        <RebocapCalMatrix
                          label="Mag"
                          pos={rebocapStatus.magTransPos}
                          negDiag={rebocapStatus.magTransNegDiag}
                        />
                      </div>
                    </div>
                    <div className="flex justify-between gap-2">
                      <Typography>Default / original node ID</Typography>
                      <Typography>
                        {rebocapStatus.defaultId != null
                          ? `${rebocapStatus.defaultId}${
                              rebocapStatus.defaultId === rebocapNode
                                ? ' (current)'
                                : ' (remembered)'
                            }`
                          : '--'}
                      </Typography>
                    </div>
                    <div className="flex justify-between gap-2">
                      <Typography>Battery voltage (tracker)</Typography>
                      <Typography>
                        {rebocapStatus.batteryVoltageV != null
                          ? `${rebocapStatus.batteryVoltageV.toFixed(3)} V${
                              rebocapStatus.batteryRawMv != null
                                ? ` (raw ${rebocapStatus.batteryRawMv} mV)`
                                : ''
                            }`
                          : '--'}
                      </Typography>
                    </div>
                    <div className="flex justify-between gap-2">
                      <Typography>Merge status (tracker)</Typography>
                      <Typography>
                        {rebocapStatus.mergeStatus != null
                          ? `${rebocapStatus.mergeStatus} (${
                              ['9-axis', '6-axis', 'gyro only', '6-axis new', '9-axis new'][
                                rebocapStatus.mergeStatus
                              ] ?? 'unknown'
                            })`
                          : '--'}
                      </Typography>
                    </div>
                    <div className="flex justify-between gap-2">
                      <Typography>RSSI receiver (dongle)</Typography>
                      <Typography>
                        {rebocapStatus.receiverRssiDbm != null
                          ? `${rebocapStatus.receiverRssiDbm} dBm`
                          : '--'}
                      </Typography>
                    </div>
                    <div className="flex justify-between gap-2">
                      <Typography>Uptime (tracker)</Typography>
                      <Typography>
                        {rebocapStatus.uptimeSec != null
                          ? `${rebocapStatus.uptimeSec} s`
                          : '--'}
                      </Typography>
                    </div>
                    <div className="flex justify-between gap-2">
                      <Typography>Health (tracker)</Typography>
                      <Typography>
                        {rebocapStatus.flashError != null ||
                        rebocapStatus.hardwareCheck != null ||
                        rebocapStatus.registerCheck != null
                          ? `flash: ${
                              rebocapStatus.flashError ? 'ERROR' : 'ok'
                            } · hardware: ${
                              rebocapStatus.hardwareCheck ?? '--'
                            } · register: ${
                              rebocapStatus.registerCheck ? 'ok' : 'fail'
                            }`
                          : '--'}
                      </Typography>
                    </div>
                    <div className="flex justify-between gap-2">
                      <Typography>Frame interval (rolling avg, shown as Home ping)</Typography>
                      <Typography>
                        {rebocapStatus.frameIntervalMs != null
                          ? `${rebocapStatus.frameIntervalMs.toFixed(1)} ms`
                          : '--'}
                      </Typography>
                    </div>
                    <div className="flex justify-between gap-2">
                      <Typography>Frequency offset (11-bit signed)</Typography>
                      <Typography>
                        {rebocapStatus.freqOffset != null
                          ? rebocapStatus.freqOffset.toFixed(1)
                          : '--'}
                      </Typography>
                    </div>
                    <div className="flex justify-between gap-2">
                      <Typography>Status flags / uptime / gyro</Typography>
                      <Typography>
                        {rebocapStatus.statusFlags != null
                          ? `0x${rebocapStatus.statusFlags
                              .toString(16)
                              .padStart(2, '0')}`
                          : '--'}
                        {(rebocapStatus.uptimeSec ?? rebocapStatus.statusCounter) !=
                        null
                          ? ` / ${
                              rebocapStatus.uptimeSec ??
                              rebocapStatus.statusCounter
                            } s`
                          : ''}
                        {rebocapStatus.statusGyro
                          ? ` / ${rebocapStatus.statusGyro.join(', ')}`
                          : ''}
                      </Typography>
                    </div>
                    <div className="flex justify-between gap-2">
                      <Typography>LED reported by tracker</Typography>
                      <Typography>
                        {rebocapStatus.rgbReported
                          ? rebocapStatus.rgbReported.join(', ')
                          : '--'}
                      </Typography>
                    </div>
                    <div className="flex justify-between gap-2">
                      <Typography>Frames / last seen</Typography>
                      <Typography>
                        {rebocapStatus.frames != null
                          ? `${rebocapStatus.frames} / ${
                              rebocapStatus.lastSeenMs ?? 0
                            } ms ago`
                          : '--'}
                      </Typography>
                    </div>
                  </div>
                </details>
              )}

              {/* Calibration */}
              <div className="flex flex-col gap-2 pt-2 border-t border-background-50">
                <Typography variant="section-title">Calibration</Typography>
                <div className="flex flex-wrap gap-2">
                  <button
                    type="button"
                    disabled={!!rebocapCalib?.active}
                    onClick={() => startRebocapCalib('gyro')}
                    className="bg-background-50 hover:bg-background-40 disabled:opacity-50 px-2 py-1 rounded-md text-sm"
                  >
                    Gyro (hold still)
                  </button>
                  <button
                    type="button"
                    disabled={!!rebocapCalib?.active}
                    onClick={() => startRebocapCalib('mag')}
                    className="bg-background-50 hover:bg-background-40 disabled:opacity-50 px-2 py-1 rounded-md text-sm"
                  >
                    Magnetometer (rotate)
                  </button>
                </div>
                {rebocapCalib?.active ? (
                  <Typography>
                    {rebocapCalib.active.type === 'gyro'
                      ? 'Gyro calibration'
                      : 'Magnetometer calibration'}{' '}
                    running: {rebocapCalib.active.remainingSec.toFixed(0)}s left,{' '}
                    {rebocapCalib.active.samples} samples
                  </Typography>
                ) : rebocapCalib?.last?.[String(rebocapNode)] ? (
                  <Typography>
                    {rebocapCalib.last[String(rebocapNode)].ok ? 'OK: ' : 'Failed: '}
                    {rebocapCalib.last[String(rebocapNode)].message}
                  </Typography>
                ) : (
                  rebocapCalibMsg && <Typography>{rebocapCalibMsg}</Typography>
                )}
              </div>

              {/* Advanced: RF / AHRS / anti-mag */}
              <details className="border-t border-background-50 pt-2">
                <summary className="cursor-pointer select-none text-sm opacity-80">
                  RF, AHRS &amp; anti-magnetic
                </summary>
                <div className="flex flex-col gap-2 pt-2">
                  <div className="flex flex-wrap gap-2 items-center">
                    <Typography>AHRS:</Typography>
                    <select
                      value={rebocapAhrsMode}
                      onChange={(e) => setRebocapAhrsMode(e.target.value)}
                      className="bg-background-60 rounded px-2 py-1"
                    >
                      <option value="4">9-axis new (default)</option>
                      <option value="0">9-axis</option>
                      <option value="3">6-axis new</option>
                      <option value="1">6-axis</option>
                      <option value="2">Gyro only</option>
                    </select>
                    <button
                      type="button"
                      onClick={() =>
                        postRebocap(
                          `/rebocap/ahrs?node=${rebocapNode}&mode=${rebocapAhrsMode}`
                        )
                      }
                      className="bg-background-50 hover:bg-background-40 px-2 py-1 rounded-md text-sm"
                    >
                      Set
                    </button>
                    <label className="flex items-center gap-1">
                      <input
                        type="checkbox"
                        checked={rebocapLegacy}
                        onChange={(e) => setRebocapLegacy(e.target.checked)}
                      />
                      <Typography>Legacy</Typography>
                    </label>
                    <button
                      type="button"
                      onClick={() =>
                        postRebocap(
                          `/rebocap/ahrs?node=${rebocapNode}&legacy=${
                            rebocapLegacy ? 1 : 0
                          }`
                        )
                      }
                      className="bg-background-50 hover:bg-background-40 px-2 py-1 rounded-md text-sm"
                    >
                      Set legacy
                    </button>
                  </div>
                  <div className="flex flex-wrap gap-2 items-center">
                    <Typography>RF power (0-18):</Typography>
                    <input
                      type="number"
                      min={0}
                      max={18}
                      value={rebocapRfPower}
                      onChange={(e) => setRebocapRfPower(e.target.value)}
                      className="w-16 bg-background-60 rounded px-2 py-1"
                    />
                    <button
                      type="button"
                      onClick={() =>
                        postRebocap(
                          `/rebocap/rfpower?node=${rebocapNode}&value=${rebocapRfPower}`
                        )
                      }
                      className="bg-background-50 hover:bg-background-40 px-2 py-1 rounded-md text-sm"
                    >
                      Apply
                    </button>
                    <Typography color="secondary">(default 10)</Typography>
                  </div>
                  <div className="flex flex-wrap gap-2 items-center">
                    <Typography>Anti-magnetic (1-40):</Typography>
                    <input
                      type="number"
                      min={1}
                      max={40}
                      value={rebocapAntiMag}
                      onChange={(e) => setRebocapAntiMag(e.target.value)}
                      className="w-16 bg-background-60 rounded px-2 py-1"
                    />
                    <button
                      type="button"
                      onClick={() =>
                        postRebocap(
                          `/rebocap/antimag?node=${rebocapNode}&value=${rebocapAntiMag}`
                        )
                      }
                      className="bg-background-50 hover:bg-background-40 px-2 py-1 rounded-md text-sm"
                    >
                      Apply
                    </button>
                  </div>
                </div>
              </details>

              {/* Advanced: node ID */}
              <details className="border-t border-background-50 pt-2">
                <summary className="cursor-pointer select-none text-sm opacity-80">
                  Change node ID (advanced)
                </summary>
                <div className="flex flex-col gap-2 pt-2">
                  <div className="flex items-center gap-2 flex-wrap">
                    <Typography>New node ID (0-14):</Typography>
                    <input
                      type="number"
                      min={0}
                      max={14}
                      value={newNodeId}
                      onChange={(e) => setNewNodeId(e.target.value)}
                      className="w-16 bg-background-60 rounded px-2 py-1"
                    />
                    <button
                      type="button"
                      disabled={!!rebocapNodeId?.busy}
                      onClick={changeRebocapNodeId}
                      className="bg-background-50 hover:bg-background-40 disabled:opacity-50 px-2 py-1 rounded-md text-sm"
                    >
                      Change ID
                    </button>
                    {rebocapStatus?.defaultId != null &&
                      rebocapStatus.defaultId !== rebocapNode && (
                        <button
                          type="button"
                          disabled={
                            !!rebocapNodeId?.busy || !!rebocapNodeId?.restoring
                          }
                          onClick={() =>
                            postRebocap(
                              `/rebocap/restoreids?node=${rebocapNode}`
                            )
                          }
                          className="bg-background-50 hover:bg-background-40 disabled:opacity-50 px-2 py-1 rounded-md text-sm"
                        >
                          Restore default ID ({rebocapStatus.defaultId})
                        </button>
                      )}
                  </div>
                  {pendingNodeId !== null && (
                    <div className="flex flex-col gap-1 rounded-md bg-background-50/60 p-2">
                      <Typography>
                        Change this tracker from node {rebocapNode} to node{' '}
                        {pendingNodeId}? This is written permanently to the
                        tracker and dongle. Make sure node {pendingNodeId} is
                        unused.
                      </Typography>
                      <div className="flex flex-wrap gap-2">
                        <button
                          type="button"
                          onClick={confirmRebocapNodeId}
                          className="bg-background-50 hover:bg-background-40 px-2 py-1 rounded-md text-sm"
                        >
                          Confirm change
                        </button>
                        <button
                          type="button"
                          onClick={() => setPendingNodeId(null)}
                          className="bg-background-50 hover:bg-background-40 px-2 py-1 rounded-md text-sm"
                        >
                          Cancel
                        </button>
                      </div>
                    </div>
                  )}
                  {rebocapNodeId?.restoring ? (
                    <Typography>
                      {rebocapNodeId.restoreMessage} ({rebocapNodeId.remaining}{' '}
                      move(s) left)
                    </Typography>
                  ) : rebocapNodeId?.busy ? (
                    <Typography>
                      {rebocapNodeId.phase}: {rebocapNodeId.message}
                    </Typography>
                  ) : rebocapNodeId?.result ? (
                    <Typography>
                      {rebocapNodeId.result.ok ? 'OK: ' : 'Failed: '}
                      {rebocapNodeId.result.message}
                    </Typography>
                  ) : null}
                </div>
              </details>
            </div>
          )}

          <div className="flex flex-col bg-background-70 p-3 rounded-lg gap-2 overflow-x-auto">
            <div className="flex justify-between">
              <Typography>
                {l10n.getString('tracker-infos-manufacturer')}
              </Typography>
              <Typography>
                {tracker?.device?.hardwareInfo?.manufacturer}
              </Typography>
            </div>
            <div className="flex justify-between">
              <Typography>
                {l10n.getString('tracker-infos-display_name')}
              </Typography>
              <Typography>{tracker?.tracker.info?.displayName}</Typography>
            </div>
            <div className="flex justify-between">
              <Typography>
                {l10n.getString('tracker-infos-custom_name')}
              </Typography>
              <Typography sentry-mask>
                {tracker?.tracker.info?.customName || '--'}
              </Typography>
            </div>
            <div className="flex justify-between">
              <Typography>{l10n.getString('tracker-infos-url')}</Typography>
              <Typography>
                {tracker?.device?.hardwareInfo?.ipAddress?.addr
                  ? `udp://${IPv4.fromNumber(
                      tracker?.device?.hardwareInfo?.ipAddress?.addr || 0
                    ).toString()}`
                  : '--'}
              </Typography>
            </div>
            <div className="flex justify-between">
              <Typography>
                {l10n.getString('tracker-infos-hardware_identifier')}
              </Typography>
              <Typography>
                {tracker?.device?.hardwareInfo?.hardwareIdentifier || '--'}
                {rebocapNode !== null ? ` (node ${rebocapNode})` : ''}
              </Typography>
            </div>
            <div className="flex justify-between">
              <Typography>
                {l10n.getString('tracker-infos-data_support')}
              </Typography>
              <Typography>
                {tracker?.tracker.info?.dataSupport
                  ? TrackerDataType[tracker?.tracker.info?.dataSupport]
                  : '--'}
              </Typography>
            </div>
            <div className="flex justify-between">
              <Typography>{l10n.getString('tracker-infos-imu')}</Typography>
              <Typography>
                {tracker?.tracker.info?.imuType
                  ? ImuType[tracker?.tracker.info?.imuType]
                  : '--'}
              </Typography>
            </div>
            <div className="flex justify-between">
              <Typography>
                {l10n.getString('tracker-infos-board_type')}
              </Typography>
              <Typography>{boardType}</Typography>
            </div>
            <div className="flex justify-between">
              <Typography>
                {l10n.getString('tracker-infos-magnetometer')}
              </Typography>
              <Typography>
                {tracker?.tracker.info?.magnetometer === undefined
                  ? '--'
                  : l10n.getString('tracker-infos-magnetometer-status-v1', {
                      status:
                        MagnetometerStatus[tracker.tracker.info.magnetometer],
                    })}
              </Typography>
            </div>
            <div className="flex justify-between">
              <Typography>
                {l10n.getString('tracker-infos-network_version')}
              </Typography>
              <Typography>
                {tracker?.device?.hardwareInfo?.networkProtocolVersion || '--'}
              </Typography>
            </div>
            {tracker?.device?.hardwareStatus?.packetsReceived !== null && (
              <>
                <div className="flex justify-between">
                  <Typography>
                    {l10n.getString('tracker-infos-packet_loss')}
                  </Typography>
                  <Typography>
                    {(
                      (tracker?.device?.hardwareStatus?.packetLoss ?? 0) * 100
                    ).toFixed(0)}
                    %
                  </Typography>
                </div>
                <div className="flex justify-between">
                  <Typography>
                    {l10n.getString('tracker-infos-packets_lost')}
                  </Typography>
                  <Typography>
                    {tracker?.device?.hardwareStatus?.packetsLost ?? '0'}
                  </Typography>
                </div>
                <div className="flex justify-between">
                  <Typography>
                    {l10n.getString('tracker-infos-packets_received')}
                  </Typography>
                  <Typography>
                    {tracker?.device?.hardwareStatus?.packetsReceived ?? '0'}
                  </Typography>
                </div>
              </>
            )}
          </div>
          {tracker?.tracker && (
            <IMUVisualizerWidget tracker={tracker?.tracker} />
          )}
        </div>
        <div className="flex flex-col flex-grow  bg-background-70 rounded-lg p-5 gap-3">
          <ArrowLink to="/">
            {l10n.getString('tracker-settings-back')}
          </ArrowLink>
          <Typography variant="main-title">
            {l10n.getString('tracker-settings-title')}
          </Typography>
          <div className="flex flex-col gap-2 w-full mt-3">
            <Typography variant="section-title">
              {l10n.getString('tracker-settings-assignment_section')}
            </Typography>
            <Typography>
              {l10n.getString(
                'tracker-settings-assignment_section-description'
              )}
            </Typography>
            <div className="flex justify-between bg-background-80 w-full p-3 rounded-lg">
              <div className="flex gap-3 items-center fill-background-10">
                {tracker?.tracker.info?.bodyPart !== BodyPart.NONE && (
                  <BodyPartIcon bodyPart={tracker?.tracker.info?.bodyPart} />
                )}
                {tracker?.tracker.info?.bodyPart === BodyPart.NONE && (
                  <WarningIcon className="fill-status-warning" />
                )}
                <Typography
                  color={classNames({
                    'text-status-warning':
                      tracker?.tracker.info?.bodyPart === BodyPart.NONE,
                  })}
                >
                  {l10n.getString(
                    'body_part-' +
                      BodyPart[tracker?.tracker.info?.bodyPart || BodyPart.NONE]
                  )}
                </Typography>
              </div>
              <div className="flex">
                <Button
                  variant="secondary"
                  onClick={() => setSelectBodypart(true)}
                >
                  {l10n.getString('tracker-settings-assignment_section-edit')}
                </Button>
              </div>
            </div>
          </div>
          {tracker?.tracker.info?.isImu && (
            <div className="flex flex-col gap-2 w-full mt-3">
              <Typography variant="section-title">
                {l10n.getString('tracker-settings-mounting_section')}
              </Typography>
              <Typography>
                {l10n.getString(
                  'tracker-settings-mounting_section-description'
                )}
              </Typography>
              <div className="flex justify-between bg-background-80 w-full p-3 rounded-lg">
                <div className="flex gap-3 items-center">
                  <BodyPartIcon bodyPart={BodyPart.NONE} />
                  <Typography>
                    {l10n.getString(
                      (rotationsLabels.find((q) =>
                        similarQuaternions(q[0], currRotation)
                      ) || [])[1] || 'tracker-rotation-custom'
                    ) +
                      (tracker?.tracker.info?.mountingResetOrientation &&
                      !similarQuaternions(
                        QuaternionFromQuatT(
                          tracker.tracker.info.mountingResetOrientation
                        ),
                        new Quaternion()
                      )
                        ? ` ${l10n.getString('tracker-rotation-overriden')}`
                        : '')}
                  </Typography>
                </div>
                <div className="flex">
                  <Button
                    variant="secondary"
                    onClick={() => setSelectRotation(true)}
                  >
                    {l10n.getString('tracker-settings-mounting_section-edit')}
                  </Button>
                </div>
              </div>
            </div>
          )}
          {tracker?.tracker.info?.isImu &&
            tracker?.tracker.info?.magnetometer !==
              MagnetometerStatus.NOT_SUPPORTED && (
              <MagnetometerToggleSetting
                settingType="tracker"
                trackerNum={tracker.tracker.trackerId?.trackerNum}
                deviceId={tracker.tracker.trackerId?.deviceId?.id}
              />
            )}
          <div className="flex flex-col gap-2 w-full mt-3 sentry-mask">
            <Typography variant="section-title">
              {l10n.getString('tracker-settings-name_section')}
            </Typography>
            <Typography>
              {l10n.getString('tracker-settings-name_section-description')}
            </Typography>
            <Input
              placeholder={l10n.getString(
                'tracker-settings-name_section-placeholder'
              )}
              type="text"
              name="trackerName"
              control={control}
              autocomplete="off"
              rules={undefined}
              label={l10n.getString('tracker-settings-name_section-label')}
            />
          </div>
          {macAddress && (
            <div className="flex flex-col gap-2 w-full mt-3">
              <Typography variant="section-title">
                {l10n.getString('tracker-settings-forget')}
              </Typography>
              <Typography>
                {l10n.getString('tracker-settings-forget-description')}
              </Typography>
              <Button
                variant="secondary"
                className="!bg-status-critical self-start"
                onClick={() => {
                  sendRPCPacket(
                    RpcMessage.ForgetDeviceRequest,
                    new ForgetDeviceRequestT(macAddress)
                  );
                  setIgnoredTracker((state) => {
                    state.add(macAddress);
                    return state;
                  });
                }}
              >
                {l10n.getString('tracker-settings-forget-label')}
              </Button>
            </div>
          )}
        </div>
      </div>
    </form>
  );
}
