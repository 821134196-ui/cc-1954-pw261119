//==============================================================================
// cal_pl_table.v
//
// Monotonic piecewise-linear calibration table with two shadow banks.
//
//  - Up to CAL_N breakpoints per bank. Each entry packs a raw 10-bit code x[k]
//    and a 16-bit calibrated value y[k] (engineering units, e.g. 0.01 %RH).
//  - The host writes every entry into the INACTIVE bank, then pulses COMMIT
//    with COMMIT_N = number of valid entries. A commit is accepted only when
//    the candidate table is monotonic: x strictly increasing and y
//    non-decreasing. On acceptance the active bank pointer swaps atomically
//    and CAL_VERSION increments. A rejected commit leaves the active table
//    untouched and asserts MONO_ERR.
//  - The conversion geometry for a given USE_BANK and raw x is returned
//    combinationally. The caller latches USE_BANK at the frame boundary, so a
//    hot commit during a frame's conversion only affects the NEXT publication.
//
// Storage: 2 banks x 16 entries x (10+16) bit = 832 FFs (small registers, not
// part of the 9 KiB RAM budget).
//==============================================================================
`timescale 1ns/1ps

module cal_pl_table #(
  parameter integer CAL_N = 16,   // max breakpoints
  parameter integer DW    = 10,    // raw code width
  parameter integer YW    = 16     // calibrated value width
) (
  input  wire              clk,
  input  wire              rst,          // synchronous active high

  // Host write port (writes always land in the inactive bank)
  input  wire              wr_en,
  input  wire [4:0]        wr_idx,       // 0 .. CAL_N-1
  input  wire [DW-1:0]     wr_x,
  input  wire [YW-1:0]     wr_y,

  // Commit port
  input  wire              commit,
  input  wire [4:0]        commit_n,     // 1 .. CAL_N

  // Status
  output reg               active_bank,  // 0 = bank A active, 1 = bank B
  output reg               cal_valid,    // at least one accepted table
  output reg  [31:0]       cal_version,
  output reg               mono_err,     // sticky: last commit rejected

  // Active-bank readback for the memory-mapped bus
  input  wire [4:0]        rd_idx,
  output wire [DW-1:0]     rd_x,
  output wire [YW-1:0]     rd_y,
  output wire [4:0]         rd_n,

  // Combinational piecewise-linear geometry for conversion
  input  wire              use_bank,
  input  wire [DW-1:0]     x,
  output reg  [YW-1:0]     geo_y0,       // lower endpoint value
  output reg  [YW-1:0]     geo_y1,       // upper endpoint value (segment high)
  output reg  [DW-1:0]     geo_x0,       // lower breakpoint code
  output reg  [DW-1:0]     geo_x1,       // upper breakpoint code
  output reg  [YW-1:0]     geo_dy,      // y1 - y0
  output reg  [DW-1:0]     geo_dx,       // x - x0
  output reg  [DW-1:0]     geo_sx,       // x1 - x0 (>0 on segment)
  output reg  [1:0]        geo_loc       // 0=clamp low, 1=clamp high, 2=segment
);

  // Two banks of tables and per-bank valid entry counts.
  reg [DW-1:0] tx [0:1][0:CAL_N-1];
  reg [YW-1:0] ty [0:1][0:CAL_N-1];
  reg [4:0]    tn [0:1];

  assign rd_x = tx[active_bank][rd_idx];
  assign rd_y = ty[active_bank][rd_idx];
  assign rd_n = tn[active_bank];

  //----------------------------------------------------------------------------
  // Monotonicity check on bank b for the first n entries.
  // x must be strictly increasing; y must be non-decreasing.
  //----------------------------------------------------------------------------
  function cal_monotonic;
    input integer b;
    input integer n;
    integer i;
    reg ok;
    begin
      ok = 1'b1;
      if (n < 1 || n > CAL_N) ok = 1'b0;
      for (i = 0; i < n - 1; i = i + 1) begin
        if (tx[b][i] >= tx[b][i+1]) ok = 1'b0;
        if (ty[b][i] >  ty[b][i+1]) ok = 1'b0;
      end
      cal_monotonic = ok;
    end
  endfunction

  //----------------------------------------------------------------------------
  // Sequential: reset defaults, host writes to inactive bank, atomic commit.
  // Default curve maps raw 0..1023 linearly to 0..10000 (0.00..100.00 %RH).
  //----------------------------------------------------------------------------
  integer i;
  always @(posedge clk) begin
    if (rst) begin
      active_bank <= 1'b0;
      cal_valid   <= 1'b1;
      cal_version <= 32'd0;
      mono_err    <= 1'b0;
      tn[0]       <= 5'd2;
      tn[1]       <= 5'd2;
      for (i = 0; i < CAL_N; i = i + 1) begin
        tx[0][i] <= {DW{1'b0}};
        ty[0][i] <= {YW{1'b0}};
        tx[1][i] <= {DW{1'b0}};
        ty[1][i] <= {YW{1'b0}};
      end
      // bank A: (0, 0) .. (1023, 10000)
      tx[0][0] <= 10'd0;    ty[0][0] <= 16'd0;
      tx[0][1] <= 10'd1023; ty[0][1] <= 16'd10000;
      // bank B starts as a copy of the default so the inactive bank is usable
      // after a hot update sequence as well.
      tx[1][0] <= 10'd0;    ty[1][0] <= 16'd0;
      tx[1][1] <= 10'd1023; ty[1][1] <= 16'd10000;
    end else begin
      // Host entry write -> inactive bank.
      if (wr_en) begin
        tx[1'b1 - active_bank][wr_idx] <= wr_x;
        ty[1'b1 - active_bank][wr_idx] <= wr_y;
      end

      // Commit candidate (inactive bank).
      if (commit) begin
        if (cal_monotonic(1'b1 - active_bank, commit_n)) begin
          tn[1'b1 - active_bank] <= commit_n;
          active_bank            <= 1'b1 - active_bank; // atomic swap
          cal_valid              <= 1'b1;
          mono_err               <= 1'b0;
          cal_version            <= cal_version + 32'd1;
        end else begin
          mono_err <= 1'b1; // active table unchanged
        end
      end
    end
  end

  //----------------------------------------------------------------------------
  // Combinational geometry lookup for the caller-selected bank.
  //----------------------------------------------------------------------------
  integer k;
  integer b;
  integer n;
  always @* begin
    b = use_bank ? 1 : 0;
    n = tn[b];
    geo_y0 = ty[b][0];
    geo_y1 = ty[b][n-1];
    geo_x0 = tx[b][0];
    geo_x1 = tx[b][n-1];
    geo_dy = ty[b][n-1] - ty[b][0];
    geo_dx = x - tx[b][0];
    geo_sx = tx[b][n-1] - tx[b][0];
    geo_loc = 2'd0; // default: clamp to low endpoint

    if (n <= 1) begin
      geo_loc = 2'd0;
    end else if (x <= tx[b][0]) begin
      geo_loc = 2'd0;
    end else if (x >= tx[b][n-1]) begin
      geo_loc = 2'd1;
    end else begin
      // Find the segment [k, k+1] containing x.
      geo_loc = 2'd0;
      for (k = 0; k < CAL_N-1; k = k + 1) begin
        if (k < n-1 && x >= tx[b][k] && x < tx[b][k+1]) begin
          geo_loc = 2'd2;
          geo_y0 = ty[b][k];
          geo_y1 = ty[b][k+1];
          geo_x0 = tx[b][k];
          geo_x1 = tx[b][k+1];
          geo_dy = ty[b][k+1] - ty[b][k];
          geo_dx = x - tx[b][k];
          geo_sx = tx[b][k+1] - tx[b][k];
        end
      end
    end
  end

endmodule
