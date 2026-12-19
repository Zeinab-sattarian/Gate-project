PROGRAM main


  VAR
    (* ---- Discrete inputs (Modbus slave 1, start 0) ---- *)
    PB_CMD     AT %IX0.0 : BOOL;  (* open / close / stop push button    *)
    ES_01      AT %IX0.1 : BOOL;  (* E-stop, NC: TRUE = healthy         *)
    PH_01      AT %IX0.2 : BOOL;  (* photocell, NC: TRUE = beam clear   *)
    LS_OPEN    AT %IX0.3 : BOOL;  (* limit switch, gate fully open      *)
    LS_CLOSED  AT %IX0.4 : BOOL;  (* limit switch, gate fully closed    *)
    PB_RESET   AT %IX0.5 : BOOL;

    (* ---- Coils ---- *)
    KM_OPEN    AT %QX0.0 : BOOL;  (* motor contactor, opening           *)
    KM_CLOSE   AT %QX0.1 : BOOL;  (* motor contactor, closing           *)
    HL_WARN    AT %QX0.2 : BOOL;  (* warning lamp                       *)
    HL_FLT     AT %QX0.3 : BOOL;  (* fault lamp                         *)

    (* ---- Holding registers written to the panel/HMI ---- *)
    ST_STATE   AT %QW0 : INT;
    FAULT_CODE AT %QW1 : INT;
  END_VAR

  VAR
    state      : INT := 9;          (* start in FAULT: power-up needs a RESET *)
    prev_state : INT := 9;
    last_dir   : INT := 1;          (* 1 = last movement was opening, 3 = closing *)

    es_trip : BOOL;
    beam_blocked : BOOL;
    lim_err : BOOL;
    f_pwr  : BOOL := TRUE;          (* power-up acknowledge *)
    f_es   : BOOL;
    f_lim  : BOOL;
    f_to   : BOOL;
    fault_any : BOOL;
    fault_cd  : INT := 0;
    mo : BOOL;
    mc : BOOL;
    moving    : BOOL;
    prewarn   : BOOL;
    blink     : BOOL;

    r_cmd   : R_TRIG;
    r_reset : R_TRIG;
    t_auto  : TON;                  (* auto-close delay *)
    t_trav  : TON;                  (* travel timeout   *)
    t_b1    : TON;                  (* blinker, 0.5 s on / 0.5 s off *)
    t_b2    : TON;
  END_VAR

(* ---------- 1. Signal conditioning ---------- *)
  es_trip      := NOT ES_01;
  beam_blocked := NOT PH_01;
  lim_err      := LS_OPEN AND LS_CLOSED;       (* impossible: sensor fault *)
  r_cmd(CLK := PB_CMD);
  r_reset(CLK := PB_RESET);

  (* ---------- 2. Fault detection (latched) ---------- *)
  IF es_trip   THEN f_es  := TRUE; END_IF;
  IF lim_err   THEN f_lim := TRUE; END_IF;
  IF t_trav.Q  THEN f_to  := TRUE; END_IF;

  (* ---------- 3. Reset: only when the cause is gone ---------- *)
  IF r_reset.Q AND (NOT es_trip) AND (NOT lim_err) THEN
    f_pwr := FALSE; f_es := FALSE; f_lim := FALSE; f_to := FALSE;
    IF LS_CLOSED THEN
      state := 0;
    ELSIF LS_OPEN THEN
      state := 2;
    ELSE
      state := 4;                               (* somewhere in the middle *)
    END_IF;
  END_IF;

  fault_any := f_pwr OR f_es OR f_lim OR f_to;

  fault_cd := 0;
  IF    f_es  THEN fault_cd := 1;
  ELSIF f_lim THEN fault_cd := 2;
  ELSIF f_to  THEN fault_cd := 3;
  ELSIF f_pwr THEN fault_cd := 4;
  END_IF;

  (* ---------- 4. State machine ---------- *)
  IF fault_any THEN
    state := 9;
  ELSE
    CASE state OF
      0: IF r_cmd.Q THEN state := 1; END_IF;

      1: IF LS_OPEN THEN
           state := 2;
         ELSIF r_cmd.Q THEN
           state := 4;
         END_IF;

      2: IF r_cmd.Q THEN
           state := 3;
         ELSIF t_auto.Q THEN
           state := 3;
         END_IF;

      3: IF beam_blocked THEN
           state := 1;                          (* safety reversal *)
         ELSIF LS_CLOSED THEN
           state := 0;
         ELSIF r_cmd.Q THEN
           state := 4;
         END_IF;

      4: IF r_cmd.Q THEN
           IF last_dir = 1 THEN state := 3; ELSE state := 1; END_IF;
         END_IF;
    END_CASE;
  END_IF;

  IF state = 1 THEN last_dir := 1; END_IF;
  IF state = 3 THEN last_dir := 3; END_IF;

  (* ---------- 5. Motor commands with interlock ---------- *)
  mo := (state = 1) AND (NOT LS_OPEN)   AND (NOT fault_any);
  mc := (state = 3) AND (NOT LS_CLOSED) AND (NOT fault_any);
  KM_OPEN  := mo AND (NOT mc);                  (* never both at once *)
  KM_CLOSE := mc AND (NOT mo);

  (* ---------- 6. Timers ---------- *)
  t_auto(IN := (state = 2) AND (NOT beam_blocked), PT := T#8s);
  moving := (state = 1) OR (state = 3);
  t_trav(IN := moving AND (state = prev_state), PT := T#15s);
  prev_state := state;

  t_b1(IN := NOT t_b2.Q, PT := T#500ms);
  t_b2(IN := t_b1.Q,     PT := T#500ms);
  blink   := t_b1.Q;
  prewarn := (state = 2) AND (t_auto.ET > T#6s);

  (* ---------- 7. Lamps and status ---------- *)
  HL_WARN := (moving OR prewarn) AND blink AND (NOT fault_any);
  HL_FLT  := fault_any;
  ST_STATE   := state;
  FAULT_CODE := fault_cd;

END_PROGRAM
