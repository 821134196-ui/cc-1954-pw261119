//==============================================================================
// tb_scenarios.v
//
// Cycle-accurate directed accounting for the four mandated edge cases:
//   S0  n=0 frame -> no-sample marker, 1-beat publish
//   S1  window not filled (7 samples) + exact percentile ranks
//   S2  whole window identical (4096 x 1023) -> both percentiles at 1023,
//       exact 1029-beat commit latency
//   S3  enter/leave same histogram bucket (500 in == 500 out) with internal
//       FIFO/histogram accounting, plus a different-bucket control
//   S4  a read capture edge placed exactly on the publish/commit clock:
//       the crossing response must be the OLD generation; the next read the
//       NEW generation; the skipped snapshot increments miss_cnt
//
// Run with Icarus: see tools/run_all.sh
//==============================================================================
`timescale 1ns/1ps

module tb_scenarios;
  localparam integer CLK_HALF_NS = 10;
  localparam integer SCAN_LAT   = 1029; // frame sampling edge -> commit edge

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
  integer k, lat, tE, tC, tE8, tC8, mcb, dnew;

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

  // Drive one sample at the CURRENT negedge (caller must be at a negedge).
  task send_one;
    input [9:0] v;
    begin
      sd = v; sv = 1'b1;
      @(posedge clk);          // DUT sample edge
      @(negedge clk);
      sv = 1'b0;
    end
  endtask

  // n identical samples with exactly `gap` clk cycles between sample edges.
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

  // Pulse frame_end one cycle; return exact beat distance E(sample)->commit.
  task do_frame;
    input [31:0] id;
    output integer lat_out;
    begin
      @(negedge clk);
      fid = id; fe = 1'b1;
      @(posedge clk); tE = $time;     // frame boundary edge E
      @(negedge clk); fe = 1'b0;
      @(posedge pdone);              // pub_done rises at the commit edge
      tC = $time;
      lat_out = (tC - tE) / 20;
      #1;
      $display("  [frame id=%0d] lat=%0d n=%0d p5=%0d p95=%0d p5h=%0d p95h=%0d nos=%0d unread=%0d miss=%0d state=%0d fcnt=%0d",
               id, lat_out, rn, p5, p95, p5h, p95h, ns, unread, mcnt, dut.state, dut.f_count);
    end
  endtask

  initial begin
    $display("=== tb_scenarios start ===");
    repeat (8) @(posedge clk);
    @(negedge clk); rst = 1'b0;
    repeat (2) @(posedge clk);

    //------------------------------------------------------------------------
    // S0: n = 0 -> no-sample marker
    //------------------------------------------------------------------------
    $display("-- S0: empty window");
    do_frame(32'd1, lat);
    chk(lat == 1, "S0 commit latency == 1 beat");
    chk(ns === 1'b1 && hs === 1'b0 && rn === 16'd0, "S0 no-sample marker/n=0");
    chk(pcnt === 32'd1 && mcnt === 32'd0, "S0 pub=1 miss=0");

    //------------------------------------------------------------------------
    // S1: window not filled, n = 7, exact 8-beat spacing
    // ranks: k5 = ceil(35/100)=1 -> min 110 ; k95 = ceil(665/100)=7 -> max 770
    //------------------------------------------------------------------------
    $display("-- S1: unfilled window n=7");
    @(negedge clk);
    send_one(10'd110); repeat (7) @(negedge clk);
    send_one(10'd220); repeat (7) @(negedge clk);
    send_one(10'd330); repeat (7) @(negedge clk);
    send_one(10'd440); repeat (7) @(negedge clk);
    send_one(10'd550); repeat (7) @(negedge clk);
    send_one(10'd660); repeat (7) @(negedge clk);
    send_one(10'd770); repeat (7) @(negedge clk);

    do_frame(32'd2, lat);
    chk(lat == SCAN_LAT, "S1 full 1024-bin scan latency == 1029");
    chk(rn === 16'd7, "S1 n == 7");
    chk(p5 === 10'd110 && p95 === 10'd770, "S1 p5=110 p95=770 (ceil ranks)");
    chk(p5h === 16'd1075, "S1 cal p5 110 -> 1075");
    chk(p95h === 16'd7526, "S1 cal p95 770 -> 7526");
    chk(stot === 32'd7 && ln === 16'd7, "S1 sample counters");
    // S0 snapshot was never consumed -> S1 commit skips it: miss == 1
    chk(mcnt === 32'd1, "S1 overwrite of unread S0 counts miss=1");
    bus_rd(8'h04, dnew);
    chk(dnew === 32'h0302_006E, "S1 bus PCT word {p95=770,p5=110}");
    bus_rd(8'h02, dnew);   // reading frame tag consumes the mailbox
    chk(dnew === 32'd2 && unread === 1'b0, "S1 frame read returns id and clears unread");
    repeat (5) @(posedge clk);

    //------------------------------------------------------------------------
    // S2: whole window identical (4096 x 1023)
    // k5=205, k95=3892; every rank lands in bin 1023
    //------------------------------------------------------------------------
    $display("-- S2: full window, all values 1023");
    send_uniform(4096, 10'd1023, 8);
    do_frame(32'd3, lat);
    chk(lat == SCAN_LAT, "S2 latency == 1029");
    chk(rn === 16'd4096, "S2 n == 4096");
    chk(p5 === 10'd1023 && p95 === 10'd1023, "S2 both percentiles == 1023");
    chk(p5h === 16'd10000 && p95h === 16'd10000, "S2 calibrated == 10000");
    repeat (5) @(posedge clk);
    chk(dut.win_n === 13'd4096, "S2 internal win_n == 4096");
    chk(dut.hist_mem[1023] === 13'd4096, "S2 hist[1023] == 4096");
    chk(dut.state === 3'd0, "S2 FSM back to IDLE after drain");
    chk(mcnt === 32'd1, "S2 consumed previous -> no new miss");

    //------------------------------------------------------------------------
    // S3: enter/leave the SAME bucket
    // Build window W3 = [500 once, 700 x 4095] (exactly 4096 new samples).
    //------------------------------------------------------------------------
    $display("-- S3: same-bucket eviction setup");
    @(negedge clk);
    send_one(10'd500); repeat (7) @(negedge clk);
    for (k = 0; k < 4095; k = k + 1) begin
      send_one(10'd700);
      repeat (7) @(negedge clk);
    end
    do_frame(32'd4, lat);
    chk(lat == SCAN_LAT, "S3a latency == 1029");
    chk(rn === 16'd4096, "S3a n == 4096");
    chk(p5 === 10'd700 && p95 === 10'd700, "S3a ranks both cross at 700");
    repeat (5) @(posedge clk);
    chk(dut.hist_mem[500] === 13'd1 && dut.hist_mem[700] === 13'd4095,
        "S3a histogram {500:1,700:4095}");

    // Trigger: newest sample 500 evicts oldest slot which also holds 500.
    $display("-- S3b: 500 enters while 500 leaves (same bucket)");
    @(negedge clk);
    send_one(10'd500);
    repeat (20) @(posedge clk);
    chk(dut.hist_mem[500] === 13'd1, "S3b hist[500] stays 1 (net zero)");
    chk(dut.hist_mem[700] === 13'd4095, "S3b hist[700] stays 4095");
    chk(dut.f_count === 10'd0, "S3b no deferred delta record");
    chk(dut.fifo_ovf === 1'b0, "S3b no FIFO overflow");
    chk(dut.ring_mem[7] === 10'd500, "S3b ring slot rotated with 500");
    do_frame(32'd5, lat);
    chk(p5 === 10'd700 && p95 === 10'd700 && rn === 16'd4096,
        "S3b frozen result unchanged after same-bucket swap");

    // Control: 800 enters, 700 leaves (different buckets).
    $display("-- S3c: control, 800 enters / 700 leaves");
    @(negedge clk);
    send_one(10'd800);
    repeat (20) @(posedge clk);
    chk(dut.hist_mem[700] === 13'd4094, "S3c hist[700] decremented to 4094");
    chk(dut.hist_mem[800] === 13'd1, "S3c hist[800] incremented to 1");
    chk(dut.hist_mem[500] === 13'd1, "S3c hist[500] untouched");
    do_frame(32'd6, lat);
    chk(p5 === 10'd700 && p95 === 10'd700, "S3c ranks still cross at 700");

    //------------------------------------------------------------------------
    // S4: read exactly across the publish clock
    // Current mailbox = F6 (700). Consume it, then build FA = all 100 and
    // FB = all 900. Align a PCT read capture edge with FB's commit edge.
    //------------------------------------------------------------------------
    $display("-- S4: read crossing publish clock");
    bus_rd(8'h02, dnew);              // consume F6
    chk(dnew === 32'd6, "S4 pre: frame tag F6 read");

    send_uniform(4096, 10'd100, 8);
    do_frame(32'd7, lat);             // FA = OLD generation OA
    chk(p5 === 10'd100 && p95 === 10'd100, "S4 FA window all 100");
    chk(unread === 1'b1 && mcnt === 32'd4, "S4 FA mailbox unread, miss still 4");
    mcb = mcnt;

    send_uniform(4096, 10'd900, 8);   // FB window all 900
    @(negedge clk);
    fid = 32'd8; fe = 1'b1;
    @(posedge clk); tE8 = $time;      // FB boundary edge
    @(negedge clk); fe = 1'b0;
    tC8 = tE8 + SCAN_LAT * 20;        // FB commit edge time

    // Drive the read strobe at the negedge immediately before the commit edge.
    while ($time < tC8 - 10) @(negedge clk);
    ba = 8'h04; re = 1'b1; we = 1'b0; pause = 1'b0;

    wait (pdone === 1'b1);            // FB commit edge reached
    wait (rv === 1'b1);               // crossing read response
    #1;
    chk(rd === 32'h0064_0064,
        "S4 read captured ON commit edge returns OLD FA (p5=p95=100)");
    chk(mcnt === mcb + 1, "S4 FB overwrites unread FA -> miss +1");
    chk(unread === 1'b1, "S4 commit priority leaves new snapshot unread");

    @(negedge clk); re = 1'b0;
    bus_rd(8'h04, dnew);
    chk(dnew === 32'h0384_0384, "S4 read after commit returns NEW FB (900)");
    bus_rd(8'h02, dnew);
    chk(dnew === 32'd8 && unread === 1'b0, "S4 post read frame id=8 consumes");

    //------------------------------------------------------------------------
    $display("=== tb_scenarios finished, errors=%0d ===", errors);
    if (errors == 0) $display("TB_SCEN_PASS");
    else            $display("TB_SCEN_FAIL");
    $finish;
  end

  initial begin
    #50_000_000;
    $display("WATCHDOG TIMEOUT");
    $finish;
  end
endmodule
