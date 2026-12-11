//==============================================================================
// hum_pct_top.v
//
// Drying-line humidity percentile statistics module.
//
// Function
//   - Accepts 10-bit raw samples (one pulse per valid sample; the system rate
//     is one sample every 8 clk cycles at 50 MHz) and keeps the latest WIN=4096
//     valid samples in a packed ring buffer.
//   - A 1024-bin histogram is indexed directly by the 10-bit code. Sliding
//     updates are maintained by evicting the ring's oldest code.
//   - On each frame_end the window is FROZEN at that clock edge: the sample
//     accepted on the same edge is applied to the live histogram atomically,
//     then a single ascending 1024-bin scan computes
//         k5  = ceil(0.05 * n) = (5*n + 99)/100
//         k95 = ceil(0.95 * n) = (95*n + 99)/100
//     and p5/p95 are the smallest codes whose cumulative count reaches k.
//     Both percentiles come from the same frozen scan / frame id.
//   - Post-freeze histogram deltas are queued in a small FIFO while the scan
//     runs (histogram is immutable for the scan) and are replayed afterwards,
//     so the live sliding window catches up without losing any sample.
//   - A monotonic piecewise-linear calibration table (dual bank, hot update)
//     converts the two raw codes to display values. The bank is latched at the
//     frame boundary; a commit during processing therefore affects only the
//     next publication.
//   - The completed record is committed atomically into a mailbox that the
//     read bus maps. While bus_pause is asserted the registered read response
//     is held unchanged. A new publication overwriting an unconsumed mailbox
//     increments miss_cnt (skipped stale snapshot); the sample path is
//     independent and never drops a sample.
//
// Timing (measured/encoded in the testbench cycle checker):
//   frame_end sampled at edge E; raw percentile commit at edge E+1029 for a
//   full 1024-bin worst-case scan (n>0), i.e. < 1100 beats after frame tail.
//   n=0 publishes at E+1 with the no-sample marker.
//
// RAM footprint (logical storage):
//   ring   4096 x 10 bit =  5120 B
//   hist   1024 x 13 bit =  1664 B   (per-bin count can reach 4096)
//   deltaF  256 x 21 bit =   672 B   (worst case ~130 records during scan)
//   --------------------------------
//   total                  =  7456 B = 7.28 KiB  (< 9 KiB)
//   Calibration banks are small flip-flop arrays (2 x 16 x 26 bit).
//
// Verilog-2005 synthesizable; simulates with Icarus Verilog 11.
//==============================================================================
`timescale 1ns/1ps

module hum_pct_top #(
  parameter integer DW    = 10,    // raw sample width / log2(number of bins)
  parameter integer WIN   = 4096,  // sliding window capacity (valid samples)
  parameter integer AW    = 12,    // ring address width = ceil(log2(WIN))
  parameter integer CNTW = 13,    // histogram count width (0..WIN)
  parameter integer CAL_N = 16     // max calibration breakpoints
) (
  input  wire               clk,
  input  wire               rst,          // synchronous active high

  // ---- sample stream -------------------------------------------------------
  input  wire               samp_valid,   // one-cycle pulse per valid sample
  input  wire [DW-1:0]      samp_data,   // 10-bit raw reading

  // ---- frame boundary / identity -----------------------------------------
  input  wire               frame_end,   // one-cycle frame tail pulse
  input  wire [31:0]        frame_id,    // frame number valid with frame_end

  // ---- memory-mapped read/write bus (synchronous to clk) ------------------
  input  wire [7:0]         bus_addr,
  input  wire [31:0]        bus_wdata,
  input  wire               bus_we,       // write strobe
  input  wire               bus_re,       // read strobe
  input  wire               bus_pause,    // 1: read channel paused, hold response
  output reg  [31:0]        bus_rdata,   // registered read response
  output reg                bus_rvalid,   // one-cycle response valid

  // ---- atomic published snapshot (direct ports, same mailbox as the bus) --
  output wire [31:0]        res_frame_id,
  output wire [15:0]        res_n,
  output wire [DW-1:0]      res_p5_raw,
  output wire [DW-1:0]      res_p95_raw,
  output wire [15:0]        res_p5_hum,
  output wire [15:0]        res_p95_hum,
  output wire               res_no_sample,
  output wire               res_has_sample,
  output wire               snap_unread,

  // ---- accounting / status ------------------------------------------------
  output reg  [31:0]        pub_cnt,      // frames published
  output reg  [31:0]        miss_cnt,     // stale snapshots skipped (overrun)
  output reg  [31:0]        samp_total_cnt,// all valid samples accepted
  output reg  [31:0]        frame_end_cnt,
  output wire [15:0]        live_n,      // current occupancy of sliding window
  output wire               busy,         // freeze/scan/convert/drain active
  output reg                pub_done      // one-cycle pulse at snapshot commit
);

  localparam integer BINS   = 1 << DW;       // 1024
  localparam [DW-1:0] LAST_BIN = BINS - 1;   // 1023
  localparam [CNTW-1:0] CNT_ONE = 1'b1;      // width-matched count increment
  localparam integer FDEPTH  = 256;
  localparam integer FAW     = 8;
  localparam integer FDW     = 2*DW + 1;     // {has_out, in_code, out_code}

  localparam [2:0] S_IDLE  = 3'd0,
                   S_SCAN  = 3'd1,
                   S_CONV  = 3'd2,
                   S_PUB   = 3'd3,
                   S_DRAIN = 3'd4;

  //--------------------------------------------------------------------------
  // Memories
  //--------------------------------------------------------------------------
  reg [DW-1:0]     ring_mem [0:WIN-1];
  reg [CNTW-1:0]   hist_mem [0:BINS-1];
  reg [FDW-1:0]    fifo_mem [0:FDEPTH-1];

  //--------------------------------------------------------------------------
  // State / datapath registers
  //--------------------------------------------------------------------------
  reg [2:0]  state;
  reg [31:0] frame_id_lat;
  reg [12:0] win_n;                 // live occupancy 0..WIN
  reg [12:0] freeze_n;              // n captured for the frozen frame
  reg [AW-1:0] ring_ptr;            // next ring write / oldest slot when full
  reg [DW-1:0] scan_addr;
  reg [13:0]  acc;                  // running CDF (max WIN)
  reg [12:0]  k5, k95;              // rank positions
  reg [DW-1:0] p5_raw, p95_raw;

  reg [1:0]  cv_phase;
  reg        cv_point;              // 0 -> p5, 1 -> p95
  reg [15:0] cv_y0, cv_y1, cv_dy;
  reg [DW-1:0] cv_dx, cv_sx, cv_loc_x0, cv_loc_x1;
  reg [1:0]  cv_loc;
  reg [15:0] cv_out;
  reg [25:0] cv_prod, cv_term;
  reg [15:0] res_p5h, res_p95h;
  reg        cal_use_bank;

  // Delta FIFO pointers / count
  reg [FAW-1:0] f_wr, f_rd;
  reg [9:0]     f_count;
  reg           fifo_ovf;

  // Pending frame while the engine is busy (frame spacing >> service time).
  reg        frame_pend;
  reg [31:0] pend_id;

  // Atomic publication mailbox
  reg [31:0] mail_frame;
  reg [15:0] mail_n;
  reg [DW-1:0] mail_p5, mail_p95;
  reg [15:0]  mail_p5h, mail_p95h;
  reg         mail_has, mail_no, mail_unread;

  // Blocking temporaries used inside the clocked block
  integer     i;
  reg [12:0]  n_start;
  reg         consume_evt;
  reg         f_push_e, f_pop_e, ovf_set_e;

  //--------------------------------------------------------------------------
  // Calibration table instance (dual bank, monotonic PL)
  //--------------------------------------------------------------------------
  wire [DW-1:0] cal_rd_x, cal_geo_x0, cal_geo_x1, cal_geo_dx, cal_geo_sx;
  wire [15:0]   cal_rd_y, cal_geo_y0, cal_geo_y1, cal_geo_dy;
  wire [4:0]    cal_rd_n;
  wire          cal_active, cal_valid, cal_mono_err;
  wire [1:0]    cal_geo_loc;
  wire [31:0]   cal_version;
  wire [DW-1:0] cal_x;
  assign cal_x = cv_point ? p95_raw : p5_raw;

  cal_pl_table #(.CAL_N(CAL_N), .DW(DW), .YW(16)) u_cal (
    .clk        (clk),
    .rst        (rst),
    .wr_en      (bus_we && (bus_addr[7:4] == 4'h1)),
    .wr_idx     ({1'b0, bus_addr[3:0]}),
    .wr_x       (bus_wdata[9:0]),
    .wr_y       (bus_wdata[31:16]),
    // Register 0x0C: a single bus write is the commit strobe; wdata[4:0] is
    // the number of valid breakpoints in the inactive bank (1..CAL_N).
    .commit     (bus_we && (bus_addr == 8'h0C)),
    .commit_n   (bus_wdata[4:0]),
    .active_bank(cal_active),
    .cal_valid  (cal_valid),
    .cal_version(cal_version),
    .mono_err   (cal_mono_err),
    .rd_idx     ({1'b0, bus_addr[3:0]}),
    .rd_x       (cal_rd_x),
    .rd_y       (cal_rd_y),
    .rd_n       (cal_rd_n),
    .use_bank   (cal_use_bank),
    .x          (cal_x),
    .geo_y0     (cal_geo_y0),
    .geo_y1     (cal_geo_y1),
    .geo_x0     (cal_geo_x0),
    .geo_x1     (cal_geo_x1),
    .geo_dy     (cal_geo_dy),
    .geo_dx     (cal_geo_dx),
    .geo_sx     (cal_geo_sx),
    .geo_loc    (cal_geo_loc)
  );

  //--------------------------------------------------------------------------
  // Bus read mux
  //--------------------------------------------------------------------------
  function [31:0] rd_mux;
    input [7:0] a;
    begin
      case (a)
        8'h01: rd_mux = {24'b0,
                         fifo_ovf,        // [7]
                         cal_mono_err,     // [6]
                         cal_valid,        // [5]
                         cal_active,       // [4]
                         mail_no,          // [3] no-sample marker
                         mail_unread,      // [2]
                         busy,             // [1]
                         mail_has};        // [0] has valid samples
        8'h02: rd_mux = mail_frame;
        8'h03: rd_mux = {16'b0, mail_n};
        8'h04: rd_mux = {6'b0, mail_p95, 6'b0, mail_p5};
        8'h05: rd_mux = {mail_p95h, mail_p5h};
        8'h06: rd_mux = miss_cnt;
        8'h07: rd_mux = pub_cnt;
        8'h08: rd_mux = samp_total_cnt;
        8'h09: rd_mux = {16'b0, live_n};
        8'h0A: rd_mux = frame_end_cnt;
        8'h0B: rd_mux = cal_version;
        8'h0E: rd_mux = {24'b0, 7'b0, fifo_ovf};
        default: begin
          if (a[7:4] == 4'h1)
            rd_mux = {cal_rd_y, 6'b0, cal_rd_x};
          else
            rd_mux = 32'h0;
        end
      endcase
    end
  endfunction

  assign res_frame_id  = mail_frame;
  assign res_n         = mail_n;
  assign res_p5_raw    = mail_p5;
  assign res_p95_raw   = mail_p95;
  assign res_p5_hum    = mail_p5h;
  assign res_p95_hum   = mail_p95h;
  assign res_no_sample= mail_no;
  assign res_has_sample= mail_has;
  assign snap_unread   = mail_unread;
  assign live_n        = {{(16-CNTW){1'b0}}, win_n};
  assign busy          = (state != S_IDLE);

  //--------------------------------------------------------------------------
  // Main sequential logic
  //--------------------------------------------------------------------------
  always @(posedge clk) begin
    if (rst) begin
      state           <= S_IDLE;
      frame_id_lat    <= 32'd0;
      win_n           <= 13'd0;
      freeze_n        <= 13'd0;
      ring_ptr        <= {AW{1'b0}};
      scan_addr       <= {DW{1'b0}};
      acc             <= 14'd0;
      k5              <= 13'd0;
      k95             <= 13'd0;
      p5_raw          <= {DW{1'b0}};
      p95_raw         <= {DW{1'b0}};
      cv_phase        <= 2'd0;
      cv_point        <= 1'b0;
      res_p5h         <= 16'd0;
      res_p95h        <= 16'd0;
      cal_use_bank    <= 1'b0;
      f_wr            <= {FAW{1'b0}};
      f_rd            <= {FAW{1'b0}};
      f_count         <= 10'd0;
      fifo_ovf        <= 1'b0;
      frame_pend      <= 1'b0;
      pend_id         <= 32'd0;
      mail_frame      <= 32'd0;
      mail_n          <= 16'd0;
      mail_p5         <= {DW{1'b0}};
      mail_p95        <= {DW{1'b0}};
      mail_p5h        <= 16'd0;
      mail_p95h       <= 16'd0;
      mail_has        <= 1'b0;
      mail_no         <= 1'b0;
      mail_unread     <= 1'b0;
      pub_cnt         <= 32'd0;
      miss_cnt        <= 32'd0;
      samp_total_cnt  <= 32'd0;
      frame_end_cnt   <= 32'd0;
      pub_done        <= 1'b0;
      bus_rdata       <= 32'd0;
      bus_rvalid      <= 1'b0;
      for (i = 0; i < BINS; i = i + 1) hist_mem[i] <= {CNTW{1'b0}};
      for (i = 0; i < WIN;  i = i + 1) ring_mem[i] <= {DW{1'b0}};
    end else begin
      // --- pulse defaults ---------------------------------------------------
      pub_done   <= 1'b0;
      bus_rvalid <= 1'b0;

      // --- blocking per-cycle temporaries ----------------------------------
      f_push_e  = 1'b0;
      f_pop_e   = 1'b0;
      ovf_set_e = 1'b0;
      n_start   = (win_n == WIN) ? 13'd4096
                                  : (win_n + (samp_valid ? 13'd1 : 13'd0));
      consume_evt = (bus_re && !bus_pause && (bus_addr == 8'h02)) ||
                    (bus_we && (bus_addr == 8'h0D) && bus_wdata[0]);

      // --- read bus response capture (pause freezes bus_rdata) --------------
      if (bus_re && !bus_pause) begin
        bus_rdata  <= rd_mux(bus_addr);
        bus_rvalid <= 1'b1;
      end

      // --- frame boundary counting / pending -------------------------------
      if (frame_end) begin
        frame_end_cnt <= frame_end_cnt + 32'd1;
        if (state != S_IDLE) begin
          frame_pend <= 1'b1;
          pend_id    <= frame_id;
        end
      end

      // --- sample intake: ring is written for EVERY valid sample -----------
      if (samp_valid) begin
        samp_total_cnt <= samp_total_cnt + 32'd1;

        if (win_n == WIN) begin
          // Window full: slot ring_ptr is the oldest sample -> evict it.
          ring_mem[ring_ptr] <= samp_data;
          ring_ptr           <= ring_ptr + 1'b1;
          if (ring_mem[ring_ptr] != samp_data) begin
            // Different bucket: histogram delta {in=samp_data, out=old}.
            if (state == S_IDLE) begin
              hist_mem[ring_mem[ring_ptr]] <= hist_mem[ring_mem[ring_ptr]] - CNT_ONE;
              hist_mem[samp_data]          <= hist_mem[samp_data] + CNT_ONE;
            end else if (f_count < FDEPTH) begin
              fifo_mem[f_wr] <= {1'b1, samp_data, ring_mem[ring_ptr]};
              f_wr           <= f_wr + 1'b1;
              f_push_e       = 1'b1;
            end else begin
              ovf_set_e = 1'b1;
            end
          end
          // Same bucket (old == new): net histogram change is zero; no
          // update / FIFO record needed. Ring still rotates the sample.
        end else begin
          // Window still filling: no eviction.
          ring_mem[ring_ptr] <= samp_data;
          ring_ptr           <= ring_ptr + 1'b1;
          win_n              <= win_n + 13'd1;
          if (state == S_IDLE) begin
            hist_mem[samp_data] <= hist_mem[samp_data] + CNT_ONE;
          end else if (f_count < FDEPTH) begin
            fifo_mem[f_wr] <= {1'b0, samp_data, {DW{1'b0}}};
            f_wr           <= f_wr + 1'b1;
            f_push_e       = 1'b1;
          end else begin
            ovf_set_e = 1'b1;
          end
        end
      end

      // --- histogram worker: replay one deferred delta per cycle in DRAIN --
      // Record layout FDW = {has_out, in_code[DW-1:0], out_code[DW-1:0]}:
      //   has_out=1: slide one bucket  out(old) -> in(new)
      //   has_out=0: pure fill, only in(new) is valid
      if (state == S_DRAIN && (f_count != 10'd0)) begin
        if (fifo_mem[f_rd][FDW-1]) begin
          hist_mem[fifo_mem[f_rd][DW-1:0]] <=
              hist_mem[fifo_mem[f_rd][DW-1:0]] - CNT_ONE;
          hist_mem[fifo_mem[f_rd][2*DW-1:DW]] <=
              hist_mem[fifo_mem[f_rd][2*DW-1:DW]] + CNT_ONE;
        end else begin
          hist_mem[fifo_mem[f_rd][2*DW-1:DW]] <=
              hist_mem[fifo_mem[f_rd][2*DW-1:DW]] + CNT_ONE;
        end
        f_rd    <= f_rd + 1'b1;
        f_pop_e = 1'b1;
      end

      // --- main frame FSM ---------------------------------------------------
      case (state)
        S_IDLE: begin
          if (frame_end) begin
            // Freeze boundary = this edge. A same-cycle sample was already
            // applied to hist_mem directly above (state was S_IDLE).
            frame_id_lat <= frame_id;
            cal_use_bank <= cal_active;
            freeze_n     <= n_start;
            if (n_start == 13'd0) begin
              p5_raw    <= {DW{1'b0}};
              p95_raw   <= {DW{1'b0}};
              res_p5h   <= 16'd0;
              res_p95h  <= 16'd0;
              state     <= S_PUB;
            end else begin
              k5         <= (5  * n_start + 99) / 100;
              k95        <= (95 * n_start + 99) / 100;
              acc        <= 14'd0;
              scan_addr  <= {DW{1'b0}};
              state      <= S_SCAN;
            end
          end else if (frame_pend) begin
            // Frame that arrived while the engine was busy.
            frame_pend   <= 1'b0;
            frame_id_lat <= pend_id;
            cal_use_bank <= cal_active;
            freeze_n     <= n_start;
            if (n_start == 13'd0) begin
              p5_raw   <= {DW{1'b0}};
              p95_raw  <= {DW{1'b0}};
              res_p5h  <= 16'd0;
              res_p95h <= 16'd0;
              state    <= S_PUB;
            end else begin
              k5        <= (5  * n_start + 99) / 100;
              k95       <= (95 * n_start + 99) / 100;
              acc       <= 14'd0;
              scan_addr <= {DW{1'b0}};
              state     <= S_SCAN;
            end
          end
        end

        S_SCAN: begin
          // Exactly one histogram bin per cycle; H is stable because all
          // post-boundary updates are queued in the FIFO.
          if ((acc < k5) && ((acc + hist_mem[scan_addr]) >= k5))
            p5_raw <= scan_addr;
          if ((acc < k95) && ((acc + hist_mem[scan_addr]) >= k95))
            p95_raw <= scan_addr;
          acc <= acc + hist_mem[scan_addr];
          if (scan_addr == LAST_BIN) begin
            cv_phase  <= 2'd0;
            cv_point  <= 1'b0;
            state     <= S_CONV;
          end else begin
            scan_addr <= scan_addr + 1'b1;
          end
        end

        S_CONV: begin
          case (cv_phase)
            2'd0: begin
              // Latch geometry for the current percentile point.
              cv_y0  <= cal_geo_y0;
              cv_y1  <= cal_geo_y1;
              cv_dy  <= cal_geo_dy;
              cv_dx  <= cal_geo_dx;
              cv_sx  <= cal_geo_sx;
              cv_loc <= cal_geo_loc;
              cv_phase <= 2'd1;
            end
            2'd1: begin
              // Exact floor piecewise-linear interpolation (synthesizable /).
              cv_prod = cv_dy * cv_dx;
              cv_term = cv_prod / {16'd0, cv_sx};
              if (cv_loc == 2'd0)
                cv_out = cv_y0;
              else if (cv_loc == 2'd1)
                cv_out = cv_y1;
              else
                cv_out = cv_y0 + cv_term[15:0];

              if (cv_point == 1'b0) res_p5h <= cv_out;
              else                  res_p95h <= cv_out;

              if (cv_point == 1'b0) begin
                cv_point  <= 1'b1;
                cv_phase  <= 2'd0;
              end else begin
                cv_phase <= 2'd2;
                state    <= S_PUB;
              end
            end
            default: ;
          endcase
        end

        S_PUB: begin
          // Atomic commit of the complete frozen record on one clock edge.
          mail_frame  <= frame_id_lat;
          mail_n      <= {{3{1'b0}}, freeze_n};
          mail_p5     <= p5_raw;
          mail_p95    <= p95_raw;
          mail_p5h    <= res_p5h;
          mail_p95h   <= res_p95h;
          mail_no     <= (freeze_n == 13'd0);
          mail_has    <= (freeze_n != 13'd0);
          if (mail_unread) miss_cnt <= miss_cnt + 32'd1; // stale snapshot skipped
          mail_unread <= 1'b1;
          pub_cnt     <= pub_cnt + 32'd1;
          pub_done    <= 1'b1;
          state       <= S_DRAIN;
        end

        S_DRAIN: begin
          // Wait until the deferred delta FIFO is fully replayed; a sample
          // pushed on the exit edge is still serviced next cycle.
          if ((f_count == 10'd0) && !f_push_e) state <= S_IDLE;
        end

        default: state <= S_IDLE;
      endcase

      // --- FIFO count is updated in exactly one place -----------------------
      f_count <= f_count + f_push_e - f_pop_e;

      // --- consumption of the mailbox (read frame tag or explicit ACK) ------
      // A commit in this same edge takes priority: the new snapshot is unread.
      if ((state != S_PUB) && consume_evt) mail_unread <= 1'b0;

      // --- sticky FIFO overflow diagnostic, cleared by writing STATUS/ERR --
      if (bus_we && (bus_addr == 8'h0E)) fifo_ovf <= 1'b0;
      else if (ovf_set_e)             fifo_ovf <= 1'b1;
    end
  end

endmodule
