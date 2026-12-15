(* The chip that is taped out (Chip.create), simulated with Hardcaml's Cyclesim and driven only
   through its pins: the host SPI port on ui_in[2:0] / uo_out[0], as the LED board's bridge and the
   Tiny Tapeout demo board's microcontroller drive it. Programs and configs come from the Python
   tools (vectors.ml), so these tests run the same bits the board runs. *)
open! Hardcaml
module Sim = Cyclesim.With_interface (Pemu_hw.Chip.I) (Pemu_hw.Chip.O)

type t =
  { sim : Sim.t
  ; i : Bits.t ref Pemu_hw.Chip.I.t
  ; o : Bits.t ref Pemu_hw.Chip.O.t
  ; mutable sck : int
  ; mutable cs_n : int
  ; mutable mosi : int
  ; mutable j3_jumper : bool (* uio6 and uio7 tied together outside the chip, open drain *)
  ; mutable trace : int list (* uo_out, one entry per clock, newest first *)
  }

let bit (b : Bits.t ref) n = (Bits.to_int !b lsr n) land 1

let set_inputs t =
  t.i.ui_in := Bits.of_int ~width:8 ((0x1F lsl 3) lor (t.mosi lsl 2) lor (t.cs_n lsl 1) lor t.sck);
  let uio_out = Bits.to_int !(t.o.uio_out) and uio_oe = Bits.to_int !(t.o.uio_oe) in
  let level p = if (uio_oe lsr p) land 1 = 1 then (uio_out lsr p) land 1 else 1 in
  let v =
    if t.j3_jumper
    then (
      let bus = level 6 land level 7 in
      0x3F lor (bus lsl 6) lor (bus lsl 7))
    else 0xFF
  in
  t.i.uio_in := Bits.of_int ~width:8 v
;;

let cycle t =
  set_inputs t;
  Cyclesim.cycle t.sim;
  t.trace <- Bits.to_int !(t.o.uo_out) :: t.trace
;;

let cycles t n =
  for _ = 1 to n do
    cycle t
  done
;;

let create () =
  let sim = Sim.create Pemu_hw.Chip.create in
  let i = Cyclesim.inputs sim and o = Cyclesim.outputs sim in
  let t = { sim; i; o; sck = 0; cs_n = 1; mosi = 0; j3_jumper = false; trace = [] } in
  i.ena := Bits.vdd;
  i.rst_n := Bits.gnd;
  cycles t 4;
  i.rst_n := Bits.vdd;
  cycles t 4;
  t
;;

(* host SPI, mode 0, MSB first, SCK = clock / 8 *)
let half = 4

let xfer_byte t out =
  let got = ref 0 in
  for k = 7 downto 0 do
    t.mosi <- (out lsr k) land 1;
    cycles t half;
    got := (!got lsl 1) lor bit t.o.uo_out 0;
    t.sck <- 1;
    cycles t half;
    t.sck <- 0
  done;
  !got
;;

let transaction t bytes =
  t.cs_n <- 0;
  cycles t half;
  let got = List.map (xfer_byte t) bytes in
  cycles t half;
  t.cs_n <- 1;
  cycles t (2 * half);
  got
;;

let be32 w = [ (w lsr 24) land 0xFF; (w lsr 16) land 0xFF; (w lsr 8) land 0xFF; w land 0xFF ]

let write t addr words =
  ignore (transaction t ((addr land 0x7F) :: List.concat_map be32 words) : int list)
;;

let read t addr =
  match transaction t ((0x80 lor addr) :: List.init 4 (fun _ -> 0)) with
  | _ :: b3 :: b2 :: b1 :: b0 :: _ -> (b3 lsl 24) lor (b2 lsl 16) lor (b1 lsl 8) lor b0
  | _ -> assert false
;;

let apply t (ws : Vectors.write list) = List.iter (fun (w : Vectors.write) -> write t w.addr w.words) ws

(* decode UART frames from the recorded uo_out[pin]: start bit, 8 data bits LSB first, stop bit *)
let uart_decode t ~pin ~bit_clocks =
  let line = Array.of_list (List.rev_map (fun v -> (v lsr pin) land 1) t.trace) in
  let n = Array.length line in
  let buf = Buffer.create 32 in
  let rec scan k =
    if k + (10 * bit_clocks) < n
    then
      if line.(k) = 1 && line.(k + 1) = 0
      then (
        let mid j = line.(k + 1 + (bit_clocks / 2) + (j * bit_clocks)) in
        let v = ref 0 in
        for j = 1 to 8 do
          v := !v lor (mid j lsl (j - 1))
        done;
        if mid 9 = 1 then Buffer.add_char buf (Char.chr !v);
        scan (k + 1 + (10 * bit_clocks)))
      else scan (k + 1)
  in
  scan 0;
  Buffer.contents buf
;;

let%expect_test "uart_tx.pio on the chip: a message out of uo_out[2]" =
  let t = create () in
  Printf.printf "chip ID 0x%08x\n" (read t 0);
  apply t Vectors.uart_setup;
  String.iter
    (fun c ->
      while (read t Vectors.reg_status lsr 3) land 1 = 1 do
        ()
      done;
      write t Vectors.uart_txf [ Char.code c ])
    Vectors.uart_message;
  cycles t (12 * Vectors.uart_bit * 2);
  let got = uart_decode t ~pin:2 ~bit_clocks:Vectors.uart_bit in
  Printf.printf "uo_out[2] carried %S (%d clocks per bit)\n" got Vectors.uart_bit;
  Printf.printf "matches what was sent: %b\n" (String.equal got Vectors.uart_message);
  [%expect
    {|
    chip ID 0x50454d55
    uo_out[2] carried "Hello from Hardcaml" (16 clocks per bit)
    matches what was sent: true
    |}]
;;

let%expect_test "can.pio on two engines, one wire: a frame sent, ACKed and received" =
  let t = create () in
  t.j3_jumper <- true;
  apply t Vectors.can_setup;
  cycles t (12 * Vectors.can_bit);
  write t Vectors.can_txf0 Vectors.can_frame;
  let rec result k =
    let ev = read t Vectors.reg_events land 6 in
    if ev <> 0 || k = 0 then ev else result (k - 1)
  in
  let ev = result 400 in
  Printf.printf "engine 0's result event: %d (2 = sent and ACKed)\n" ev;
  let want = List.length Vectors.can_model_rx in
  let rec drain acc k =
    if List.length acc = want || k = 0
    then List.rev acc
    else if (read t Vectors.reg_status lsr 4) land 1 = 0
    then drain (read t Vectors.can_rxf1 :: acc) (k - 1)
    else drain acc (k - 1)
  in
  let rx = drain [] 2000 in
  (* word 0 is the start-of-frame timestamp on the chip's clock; the rest are the frame's bits *)
  Printf.printf "engine 1 received %d words, timestamped: %b\n" (List.length rx) (List.hd rx <> 0);
  Printf.printf
    "frame bits equal the golden model's: %b\n"
    (List.tl rx = List.tl Vectors.can_model_rx);
  [%expect
    {|
    engine 0's result event: 2 (2 = sent and ACKed)
    engine 1 received 4 words, timestamped: true
    frame bits equal the golden model's: true
    |}]
;;
