//==============================================================================
// tb_cosim.v
//
// Generic command-script executor used with tools/ref_model.py.
//
// Plusargs:
//   +CMD=<path>  whitespace-separated command script (see ref_model.py header)
//   +OUT=<path>  output log, one line per publication / bus read:
//                  PUB <id> <n> <p5> <p95> <p5h> <p95h> <miss>
//                  RD  <addr> <rdata_hex8>
//
// The executor paces every command through the same clocked interface as the
// directed benches; frame commands wait for pub_done and then for the DRAIN
// state to return to IDLE, so every sample is applied through the normal
// intake path before the next command. The independent Python golden model
// produces the matching expected log; tools/run_all.sh compares them.
//
// Verilog-2005 + Icarus Verilog 11.
//==============================================================================
`timescale 1ns/1ps

module tb_cosim;
  reg clk = 0;
  always #10 clk = ~clk;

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

  integer fd = 0, outfd = 0, rc = 0, ncmd = 0;
  reg [1023:0] cmdpath;
  reg [1023:0] outpath;
  reg [7:0] op;
  integer a, b;

  // One sample pulse. gap is accepted for script compatibility; the executor
  // always gives the DUT at least one full cycle per sample.
  task c_sample;
    input [9:0] v;
    input integer gap;
    integer g;
    begin
      @(negedge clk);
      sd = v; sv = 1'b1;
      @(posedge clk);          // DUT sample edge
      @(negedge clk);
      sv = 1'b0;
      for (g = 1; g < gap; g = g + 1) @(negedge clk);
    end
  endtask

  // Frame command: drive the tail pulse, wait for the atomic commit, log the
  // published record from the direct mailbox ports, then let DRAIN finish.
  task c_frame;
    input integer idv;
    begin
      @(negedge clk);
      fid = idv[31:0]; fe = 1'b1;
      @(posedge clk);
      @(negedge clk);
      fe = 1'b0;
      @(posedge pdone);
      #1;
      $fdisplay(outfd, "PUB %0d %0d %0d %0d %0d %0d %0d",
                idv, rn, p5, p95, p5h, p95h, mcnt);
      repeat (4) @(posedge clk);
    end
  endtask

  task c_rd;
    input integer addr;
    begin
      @(negedge clk);
      ba = addr[7:0]; re = 1'b1; we = 1'b0; pause = 1'b0;
      @(posedge clk);          // registered capture edge
      @(negedge clk);
      re = 1'b0;
      $fdisplay(outfd, "RD %0d %08h", addr, rd);
    end
  endtask

  task c_wr;
    input integer addr;
    input integer data;
    begin
      @(negedge clk);
      ba = addr[7:0]; wd = data[31:0]; we = 1'b1; re = 1'b0;
      @(posedge clk);
      @(negedge clk);
      we = 1'b0;
    end
  endtask

  initial begin
    if (!$value$plusargs("CMD=%s", cmdpath)) begin
      $display("TB_COSIM_ERROR: missing +CMD=...");
      $finish;
    end
    if (!$value$plusargs("OUT=%s", outpath)) begin
      $display("TB_COSIM_ERROR: missing +OUT=...");
      $finish;
    end

    fd = $fopen(cmdpath, "r");
    if (fd == 0) begin
      $display("TB_COSIM_ERROR: cannot open CMD %0s", cmdpath);
      $finish;
    end
    outfd = $fopen(outpath, "w");
    if (outfd == 0) begin
      $display("TB_COSIM_ERROR: cannot open OUT %0s", outpath);
      $finish;
    end

    repeat (8) @(posedge clk);
    @(negedge clk); rst = 1'b0;
    repeat (2) @(posedge clk);

    while (!$feof(fd)) begin
      rc = $fscanf(fd, " %c", op);
      if (rc != 1) begin
        $display("TB_COSIM note: end of command stream (fscanf rc=%0d)", rc);
      end else begin
        ncmd = ncmd + 1;
        case (op)
          8'h53: begin // 'S' sample
            rc = $fscanf(fd, "%d %d", a, b);
            c_sample(a[9:0], b);
          end
          8'h46: begin // 'F' frame
            rc = $fscanf(fd, "%d", a);
            c_frame(a);
          end
          8'h52: begin // 'R' bus read
            rc = $fscanf(fd, "%d", a);
            c_rd(a);
          end
          8'h57: begin // 'W' bus write
            rc = $fscanf(fd, "%d %d", a, b);
            c_wr(a, b);
          end
          8'h50: begin // 'P' pause level
            rc = $fscanf(fd, "%d", a);
            @(negedge clk); pause = a[0];
          end
          8'h54: begin // 'T' wait cycles
            rc = $fscanf(fd, "%d", a);
            repeat (a) @(posedge clk);
          end
          default: begin
            $display("TB_COSIM_ERROR: unknown opcode %02h at command %0d", op, ncmd);
            $fclose(outfd); $fclose(fd);
            $finish;
          end
        endcase
      end
    end

    $fclose(outfd);
    $fclose(fd);
    $display("TB_COSIM_DONE commands=%0d", ncmd);
    $finish;
  end

  initial begin
    #100_000_000;
    $display("TB_COSIM_WATCHDOG TIMEOUT");
    $finish;
  end
endmodule
