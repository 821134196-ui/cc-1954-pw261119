//==============================================================================
// tb_bus_cal.v
//
// Directed protocol + calibration accounting for hum_pct_top:
//   P1 register map / registered read response + one-cycle rvalid pulse
//   P2 bus_pause: every read capture while pause=1 is ignored; bus_rdata is
//      held cycle-by-cycle (8-beat loop with changing addresses) and remains
//      held across a full 1029-beat frame publication; a paused read of
//      register 0x02 must NOT consume the mailbox
//   P3 miss accounting sequence F0(empty,consumed) -> B(n=2) -> C(n=3,
//      miss=1) -> D(n=4 packed 0x0190_0064, miss=2); resume read returns D;
//      read 0x02 returns id=103 and consumes
//   P4 default monotonic table conversion: 512 -> 5004
//   P5 hot update to 2-point table (0,0)-(1023,20000), version/status/readback
//   P6 commit of a third table DURING the 1024-bin scan of F201: the in-flight
//      frame keeps the latched bank (512 -> 10009); the next frame uses the
//      new bank (512 -> 15014) -- next-publication-only hot update
//   P7 rejected non-monotonic commit sticks mono_err, keeps version/active
//      and the active conversion (512 -> 15014)
//   P8 accepted 3-point PL table (0,0)-(512,1000)-(1023,10000):
//      x=256 -> 500 (exact midpoint), x=768 -> 5508 (floor interpolation)
//
// Run with Icarus: see tools/run_all.sh
//==============================================================================
`timescale 1ns/1ps

module tb_bus_cal;
  localparam integer CLK_HALF_NS = 10;
  localparam integer SCAN_LAT   = 1029;

  reg clk = 0;
  always #CLK_HALF_NS clk = ~clk;

  reg rst = 1;
  reg sv = 0; reg [9:0] sd = 0;
  reg fe = 0; reg [31:0] fid = 0;
  reg [7:0] ba = 0; reg [31:0] wd = 0;
  reg we = 0, re = 0, pause = 0;
  wire [31:0] rd; wire rv;
  wire [31:0] rfid; wire [15:0] rn;
  wire [9:0] p5, p95; wire [15:0] p5h, p95h;
  wire ns, hs, unread;
  wire [31:0] pcnt, mcnt, stot, fcnt;
  wire [15:0] ln; wire busy; wire pdone;

  integer errors = 0;
  integer k, pc, tE, tC, lat;
  reg [31:0] HOLD;

  hum_pct_top dut (
    .clk(clk), .rst(rst), .samp_valid(sv), .samp_data(sd),
    .frame_end(fe), .frame_id(fid),
    .bus_addr(ba), .bus_wdata(wd), .bus_we(we), .bus_re(re),
    .bus_pause(pause), .bus_rdata(rd), .bus_rvalid(rv),
    .res_frame_id(rfid), .res_n(rn), .res_p5_raw(p5), .res_p95_raw(p95),
    .res_p5_hum(p5h), .res_p95_hum(p95h), .res_no_sample(ns),
    .res_has_sample(hs), .snap_unread(unread),
    .pub_cnt(pcnt), .miss_cnt(mcnt), .samp_total_cnt(stot),
    .frame_end_cnt(fcnt), .live_n(ln), .busy(busy), .pub_done(pdone)
  );

  task chk;
    input cond;
    input [511:0] msg;
    begin
      if (cond !== 1'b1) begin
        errors = errors + 1;
        $display("  [FAIL t=%0t] %0s", $time, msg);
      end
    end
  endtask

  // Drive one sample at the current negedge (caller aligned).
  task send_one;
    input [9:0] v;
    begin
      sd = v; sv = 1'b1;
      @(posedge clk);          // DUT sample edge
      @(negedge clk);
      sv = 1'b0;
    end
  endtask

  // n identical samples with `gap` clk cycles between sample edges.
  task send_uniform;
    input integer n;
    input [9:0] v;
    input integer gap;
    integer i;
    begin
      @(negedge clk);
      for (i = 0; i < n; i = i + 1) begin
        send_one(v);
        repeat (gap - 1) @(negedge clk);
      end
    end
  endtask

  // Two (or more) distinct samples with the standard 8-beat spacing.
  task send_list2;
    input [9:0] v1;
    input [9:0] v2;
    begin
      @(negedge clk);
      send_one(v1); repeat (7) @(negedge clk);
      send_one(v2); repeat (7) @(negedge clk);
    end
  endtask

  task send_list3;
    input [9:0] v1;
    input [9:0] v2;
    input [9:0] v3;
    begin
      @(negedge clk);
      send_one(v1); repeat (7) @(negedge clk);
      send_one(v2); repeat (7) @(negedge clk);
      send_one(v3); repeat (7) @(negedge clk);
    end
  endtask

  task send_list4;
    input [9:0] v1;
    input [9:0] v2;
    input [9:0] v3;
    input [9:0] v4;
    begin
      @(negedge clk);
      send_one(v1); repeat (7) @(negedge clk);
      send_one(v2); repeat (7) @(negedge clk);
      send_one(v3); repeat (7) @(negedge clk);
      send_one(v4); repeat (7) @(negedge clk);
    end
  endtask

  // Plain bus read; returns the registered response sampled after capture.
  task bus_rd;
    input [7:0] addr;
    output [31:0] dat;
    begin
      @(negedge clk);
      ba = addr; re = 1'b1; we = 1'b0; pause = 1'b0;
      @(posedge clk);
      @(negedge clk);
      re = 1'b0;
      dat = rd;
    end
  endtask

  // Bus read with protocol checks: rvalid pulses exactly one cycle and the
  // registered response equals exp. Failures print full actual values.
  task bus_read_expect;
    input [7:0] addr;
    input [31:0] exp;
    input [511:0] msg;
    begin
      @(negedge clk);
      ba = addr; re = 1'b1; we = 1'b0; pause = 1'b0;
      @(posedge clk);
      #1;
      if (rv !== 1'b1) begin
        errors = errors + 1;
        $display("  [FAIL t=%0t] %0s : rvalid=%b want 1", $time, msg, rv);
      end
      if (rd !== exp) begin
        errors = errors + 1;
        $display("  [FAIL t=%0t] %0s : rdata=%08h want %08h", $time, msg, rd, exp);
      end
      @(negedge clk);
      re = 1'b0;
      @(posedge clk);
      #1;
      if (rv !== 1'b0) begin
        errors = errors + 1;
        $display("  [FAIL t=%0t] %0s : rvalid stayed high after pulse", $time, msg);
      end
    end
  endtask

  task bus_wr;
    input [7:0] addr;
    input [31:0] data;
    begin
      @(negedge clk);
      ba = addr; wd = data; we = 1'b1; re = 1'b0;
      @(posedge clk);
      @(negedge clk);
      we = 1'b0;
    end
  endtask

  // Pulse frame_end and wait for the commit; return measured beat latency.
  task do_frame;
    input [31:0] id;
    output integer lat_out;
    begin
      @(negedge clk);
      fid = id; fe = 1'b1;
      @(posedge clk); tE = $time;
      @(negedge clk); fe = 1'b0;
      @(posedge pdone);
      tC = $time;
      lat_out = (tC - tE) / 20;
      #1;
      $display("  [frame id=%0d] lat=%0d n=%0d p5=%0d p95=%0d p5h=%0d p95h=%0d nos=%0d unread=%0d miss=%0d state=%0d",
               id, lat_out, rn, p5, p95, p5h, p95h, ns, unread, mcnt, dut.state);
      repeat (4) @(posedge clk);   // let S_DRAIN return to S_IDLE
    end
  endtask

  initial begin
    $display("=== tb_bus_cal start ===");
    repeat (8) @(posedge clk);
    @(negedge clk); rst = 1'b0;
    repeat (2) @(posedge clk);

    //------------------------------------------------------------------------
    // P1 + P3 setup: F0 = empty frame id=90 -> marker, 1-beat publish.
    //------------------------------------------------------------------------
    $display("-- P1/P3: empty F0 id=90");
    do_frame(32'd90, lat);
    chk(lat == 1, "P1 F0 latency == 1");
    chk(ns === 1'b1 && hs === 1'b0 && rn === 16'd0, "P1 F0 no-sample marker");
    chk(pcnt === 32'd1, "P1 pub_cnt == 1");

    bus_read_expect(8'h02, 32'd90, "P1 read 0x02 returns F0 id");
    chk(unread === 1'b0, "P1 reading 0x02 consumes F0 mailbox");
    bus_read_expect(8'h0B, 32'd0, "P1 cal_version == 0 at reset");
    // status: cal_valid(bit5)=1, mail_no(bit3)=1 -> 0x28 (unread now clear)
    bus_read_expect(8'h01, 32'h0000_0028, "P1 STATUS after F0 consumed");
    bus_read_expect(8'h0E, 32'h0000_0000, "P1 ERR/fifo_ovf == 0");

    // A normal read of pub_cnt loads bus_rdata with the known HOLD word.
    bus_read_expect(8'h07, 32'd1, "P2 read 0x07 pub_cnt == 1 (hold sentinel)");
    HOLD = 32'd1;

    //------------------------------------------------------------------------
    // P2: pause asserted -> 8 capture attempts on changing addresses must
    // produce no rvalid and must keep bus_rdata == HOLD cycle by cycle.
    //------------------------------------------------------------------------
    $display("-- P2: bus_pause hold, 8 cycles");
    @(negedge clk);
    pause = 1'b1; re = 1'b1;
    for (pc = 0; pc < 8; pc = pc + 1) begin
      case (pc % 4)
        0: ba = 8'h01;
        1: ba = 8'h02;
        2: ba = 8'h04;
        default: ba = 8'h0B;
      endcase
      @(posedge clk);
      #1;
      chk(rv === 1'b0, "P2 paused read must not raise rvalid");
      chk(rd === HOLD, "P2 bus_rdata held unchanged while paused");
      @(negedge clk);
    end
    re = 1'b0;
    // pause stays asserted for the frame sequence below

    //------------------------------------------------------------------------
    // P3: B = [100,200] id=101 (n=2: k5=1 ->100, k95=2 ->200).
    // F0 was consumed and no successful read happened during pause, so the
    // mailbox is empty at B commit -> miss stays 0; B becomes unread.
    //------------------------------------------------------------------------
    $display("-- P3: B id=101 window [100,200] under pause");
    send_list2(10'd100, 10'd200);
    do_frame(32'd101, lat);
    chk(lat == SCAN_LAT, "P3 B latency == 1029");
    chk(rn === 16'd2 && p5 === 10'd100 && p95 === 10'd200, "P3 B ranks 100/200");
    chk(mcnt === 32'd0, "P3 B overwrites consumed mailbox -> miss == 0");
    chk(unread === 1'b1, "P3 B mailbox unread");
    chk(rd === HOLD, "P2/P3 bus_rdata still held across B publication");

    // A paused read of 0x02 must NOT consume B.
    @(negedge clk);
    ba = 8'h02; re = 1'b1; pause = 1'b1;
    @(posedge clk); #1;
    chk(rv === 1'b0 && rd === HOLD, "P2 paused 0x02 ignored, response held");
    @(negedge clk);
    re = 1'b0;
    chk(unread === 1'b1, "P2 paused 0x02 does not consume mailbox");

    // C = [100,200,300] id=102 (n=3: k5=ceil(15/100)=1 ->100;
    // k95=ceil(285/100)=3 ->300). Overwrites unread B -> miss=1.
    $display("-- P3: C id=102 window [100,200,300]");
    send_one(10'd300); repeat (7) @(negedge clk);
    do_frame(32'd102, lat);
    chk(rn === 16'd3 && p5 === 10'd100 && p95 === 10'd300, "P3 C ranks 100/300");
    chk(mcnt === 32'd1, "P3 C overwrites unread B -> miss == 1");

    // D = [100,200,300,400] id=103 (n=4: k5=1 ->100; k95=ceil(380/100)=4
    // ->400). Packed PCT word = {p95=400=0x190, p5=100=0x064}.
    $display("-- P3: D id=103 window [100,200,300,400]");
    send_one(10'd400); repeat (7) @(negedge clk);
    do_frame(32'd103, lat);
    chk(rn === 16'd4 && p5 === 10'd100 && p95 === 10'd400, "P3 D ranks 100/400");
    chk(mcnt === 32'd2, "P3 D overwrites unread C -> miss == 2");
    chk(dut.f_count === 10'd0 && dut.fifo_ovf === 1'b0 && dut.state === 3'd0,
        "P3 D back to IDLE, FIFO drained, no overflow");

    // Resume the read bus: first read returns D's PCT word; 0x02 returns id
    // 103 and consumes D.
    $display("-- P3: resume bus, read D");
    @(negedge clk); pause = 1'b0;
    bus_read_expect(8'h04, 32'h0190_0064, "P3 resume read 0x04 returns D packed");
    bus_read_expect(8'h02, 32'd103, "P3 read 0x02 returns D frame id 103");
    chk(unread === 1'b0, "P3 D consumed");
    bus_read_expect(8'h06, 32'd2, "P3 miss_cnt == 2");
    bus_read_expect(8'h07, 32'd4, "P3 pub_cnt == 4 (F0,B,C,D)");
    bus_read_expect(8'h08, 32'd4, "P3 samp_total_cnt == 4");
    bus_read_expect(8'h0A, 32'd4, "P3 frame_end_cnt == 4");
    bus_read_expect(8'h09, 32'd4, "P3 live_n == 4");
    bus_read_expect(8'h01, 32'h0000_0021, "P3 STATUS final (valid,has; unread clear)");

    //------------------------------------------------------------------------
    // P4: default table (0,0)-(1023,10000); 4096 x 512 -> both raw = 512 and
    // calibrated floor(10000*512/1023) = 5004 = 0x138C.
    //------------------------------------------------------------------------
    $display("-- P4: default calibration x=512 -> 5004");
    send_uniform(4096, 10'd512, 8);
    do_frame(32'd200, lat);
    chk(lat == SCAN_LAT, "P4 latency == 1029");
    chk(p5 === 10'd512 && p95 === 10'd512, "P4 raw both 512");
    chk(p5h === 16'd5004 && p95h === 16'd5004, "P4 default PL 512 -> 5004");
    bus_read_expect(8'h05, 32'h138C_138C, "P4 bus 0x05 packed hum 5004/5004");
    bus_rd(8'h02, k); // consume F200 (k reused as temp dat)

    //------------------------------------------------------------------------
    // P5: hot update T2 = (0,0),(1023,20000) into the inactive bank, commit
    // n=2. Expected version 1, active bank bit4=1, mono_err bit6=0.
    //------------------------------------------------------------------------
    $display("-- P5: hot update T2 slope 20000");
    bus_wr(8'h10, 32'h0000_0000);                 // idx0 x=0    y=0 (inactive B)
    bus_wr(8'h11, 32'h4E20_03FF);                 // idx1 x=1023 y=20000 (inactive B)
    // Readback mux exposes the ACTIVE bank only; before commit active is the
    // default bank A, whose idx1 is still (1023,10000) = 0x2710_03FF.
    bus_read_expect(8'h10, 32'h0000_0000, "P5 pre-commit active readback idx0");
    bus_read_expect(8'h11, 32'h2710_03FF, "P5 pre-commit readback shows active default bank");
    bus_wr(8'h0C, 32'h0000_0002);                 // commit n=2, bit0=1
    bus_read_expect(8'h0B, 32'd1, "P5 cal_version == 1");
    // valid(bit5)+active(bit4)+mail_has(bit0, F200 consumed but flag sticks)
    bus_read_expect(8'h01, 32'h0000_0031, "P5 STATUS cal_valid+cal_active+has");
    bus_read_expect(8'h10, 32'h0000_0000, "P5 active readback idx0");
    bus_read_expect(8'h11, 32'h4E20_03FF, "P5 active readback idx1 now T2");

    //------------------------------------------------------------------------
    // P6: prepare T3 = (0,0),(1023,30000) in the now-inactive bank A, then
    // launch F201 (all 512) and pulse the T3 COMMIT at beat E+401, inside the
    // scan. F201 must convert with the frame-latched bank = T2:
    //   floor(20000*512/1023) = 10009.
    // The next frame F202 must use T3: floor(30000*512/1023) = 15014.
    //------------------------------------------------------------------------
    $display("-- P6: mid-scan commit T3, next-publication-only");
    bus_wr(8'h10, 32'h0000_0000);                 // bank A idx0
    bus_wr(8'h11, 32'h7530_03FF);                 // bank A idx1 y=30000

    send_uniform(4096, 10'd512, 8);
    @(negedge clk);
    fid = 32'd201; fe = 1'b1;
    @(posedge clk); tE = $time;                   // F201 boundary E
    @(negedge clk); fe = 1'b0;
    repeat (400) @(posedge clk);                  // reach E+400
    @(negedge clk);
    ba = 8'h0C; wd = 32'h0000_0002; we = 1'b1; re = 1'b0; // commit captured E+401
    @(posedge clk);
    @(negedge clk);
    we = 1'b0;

    @(posedge pdone);
    #1;
    $display("  [frame id=201 midcommit] n=%0d p5=%0d p95=%0d p5h=%0d p95h=%0d ver=%0d",
             rn, p5, p95, p5h, p95h, dut.cal_version);
    chk(p5 === 10'd512 && p95 === 10'd512, "P6 F201 raw 512");
    chk(p5h === 16'd10009 && p95h === 16'd10009,
        "P6 in-flight F201 keeps latched T2 bank -> 10009");
    chk(dut.cal_version === 32'd2, "P6 mid-scan commit accepted -> version 2");
    repeat (4) @(posedge clk);

    send_uniform(4096, 10'd512, 8);
    do_frame(32'd202, lat);
    chk(p5h === 16'd15014 && p95h === 16'd15014,
        "P6 next F202 uses new T3 bank -> 15014");
    bus_rd(8'h02, k); // consume F202

    //------------------------------------------------------------------------
    // P7: rejected non-monotonic table in inactive bank B:
    // (0,5000) -> (1023,1000): x increases but y decreases.
    //------------------------------------------------------------------------
    $display("-- P7: reject non-monotonic commit");
    bus_wr(8'h10, 32'h1388_0000);                 // idx0 x=0    y=5000
    bus_wr(8'h11, 32'h03E8_03FF);                 // idx1 x=1023 y=1000
    bus_wr(8'h0C, 32'h0000_0002);                 // commit n=2 -> reject
    bus_read_expect(8'h0B, 32'd2, "P7 version unchanged == 2");
    // mono_err(bit6)+cal_valid(bit5)+mail_has(bit0); active bank is A(bit4=0)
    bus_read_expect(8'h01, 32'h0000_0061, "P7 STATUS mono_err+valid+has");
    bus_read_expect(8'h11, 32'h7530_03FF, "P7 active bank still T3 readback");
    send_uniform(4096, 10'd512, 8);
    do_frame(32'd203, lat);
    chk(p5h === 16'd15014 && p95h === 16'd15014,
        "P7 rejected commit leaves active T3 -> 15014");
    bus_rd(8'h02, k);

    //------------------------------------------------------------------------
    // P8: accepted 3-point PL T4 = (0,0),(512,1000),(1023,10000) into the
    // inactive bank B; version -> 3 and mono_err clears.
    // x=256 on segment [0,512]: 1000*256/512 = 500.
    // x=768 on segment [512,1023]: 1000 + floor(9000*256/511) = 5508.
    //------------------------------------------------------------------------
    $display("-- P8: 3-point piecewise-linear interpolation");
    bus_wr(8'h10, 32'h0000_0000);                 // (0,0)
    bus_wr(8'h11, 32'h03E8_0200);                 // (512,1000)
    bus_wr(8'h12, 32'h2710_03FF);                 // (1023,10000)
    bus_wr(8'h0C, 32'h0000_0003);                 // commit n=3
    bus_read_expect(8'h0B, 32'd3, "P8 version == 3");
    // accepted commit clears mono_err: valid(5)+active(4)+mail_has(0) = 0x31
    bus_read_expect(8'h01, 32'h0000_0031, "P8 STATUS valid+active+has, mono clear");
    bus_read_expect(8'h11, 32'h03E8_0200, "P8 readback mid breakpoint");
    bus_read_expect(8'h12, 32'h2710_03FF, "P8 readback high breakpoint");

    send_uniform(4096, 10'd256, 8);
    do_frame(32'd204, lat);
    chk(p5 === 10'd256 && p95 === 10'd256, "P8 F204 raw 256");
    chk(p5h === 16'd500 && p95h === 16'd500, "P8 PL x=256 -> 500");
    bus_rd(8'h02, k);

    send_uniform(4096, 10'd768, 8);
    do_frame(32'd205, lat);
    chk(p5 === 10'd768 && p95 === 10'd768, "P8 F205 raw 768");
    chk(p5h === 16'd5508 && p95h === 16'd5508, "P8 PL x=768 -> 5508");
    bus_rd(8'h02, k);

    //------------------------------------------------------------------------
    $display("=== tb_bus_cal finished, errors=%0d ===", errors);
    if (errors == 0) $display("TB_BUS_CAL_PASS");
    else            $display("TB_BUS_CAL_FAIL");
    $finish;
  end

  initial begin
    #80_000_000;
    $display("WATCHDOG TIMEOUT");
    $finish;
  end
endmodule
