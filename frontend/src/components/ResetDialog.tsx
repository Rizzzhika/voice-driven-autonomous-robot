import { useEffect, useRef } from "react";
import type { RobotState } from "../types";

interface Props {
  state: RobotState | null;
  busy: boolean;
  error: string | null;
  onConfirm: () => void;
  onClose: () => void;
}

export function ResetDialog({ state, busy, error, onConfirm, onClose }: Props) {
  const dlg = useRef<HTMLDialogElement>(null);
  useEffect(() => {
    dlg.current?.showModal();
  }, []);
  const blocked = state?.estop.reset_blocked_reason;

  return (
    <dialog ref={dlg} className="dialog" onCancel={onClose}>
      <h3>Reset &amp; clear emergency stop?</h3>
      <ul>
        <li>The robot checks the physical E-stop is released and no hardware fault is active.</li>
        <li>The STM32 must confirm its motor latch is cleared.</li>
        <li>The robot becomes <b>IDLE and stays still</b>. The previous task is cleared and will <b>not</b> resume.</li>
        <li>Check the area around the robot is safe.</li>
      </ul>
      {blocked && <div className="dialog__blocked">Robot reports: {blocked}</div>}
      {error && <div className="dialog__error">{error}</div>}
      <div className="dialog__row">
        <button className="ghost" onClick={onClose} autoFocus>
          Keep stopped
        </button>
        <button className="btn-reset" onClick={onConfirm} disabled={busy || !!blocked}>
          {busy ? "Resetting…" : "RESET & CLEAR"}
        </button>
      </div>
    </dialog>
  );
}
