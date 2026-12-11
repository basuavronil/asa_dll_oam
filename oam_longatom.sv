// LongAtom buffer and control (5.5.3.7, 5.5.3.8). Write CADs of LongAtom frames are held here and
// replayed on LongAtomClose. `broken` records a lost or out-of-order frame, an overflow, or an
// abort; a broken atom is answered with "Write fail" for every buffered Write.
module oam_longatom
  import dll_pkg::*;
(
  input  logic        clk,
  input  logic        rst_n,
  input  logic        op_longatom,     // a LongAtom CAD was received
  input  logic [4:0]  op_cnt,          // its frame counter
  input  logic        op_abort,        // corrupt frame / frame without LongAtom inside an atom
  input  logic        op_clear,        // atom finished (after replay): reset everything
  output logic        open,            // between first LongAtom and LongAtomClose
  output logic        broken,
  input  logic        wr_push,
  input  logic [39:0] wr_data,         // {domain[2:0], dlp[5:0], addr[14:0], data[15:0]}
  input  logic        rd_pop,
  output logic [39:0] rd_data,
  output logic        rd_empty
);
  logic [4:0] exp_cnt;
  logic       full;
  logic [$clog2(LA_DEPTH):0] cnt_unused;

  oam_fifo #(.W(40), .DEPTH(LA_DEPTH)) u_fifo (
    .clk, .rst_n, .flush(op_clear), .push(wr_push), .din(wr_data), .full,
    .pop(rd_pop), .dout(rd_data), .empty(rd_empty), .count(cnt_unused));

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      open <= 1'b0; broken <= 1'b0; exp_cnt <= '0;
    end else if (op_clear) begin
      open <= 1'b0; broken <= 1'b0; exp_cnt <= '0;
    end else begin
      if (op_longatom) begin
        open <= 1'b1;
        exp_cnt <= exp_cnt + 5'd1;
        // frames are numbered 0,1,2..; at most 31 LongAtom frames, the 32nd must close
        if (op_cnt != exp_cnt || exp_cnt >= 5'd31) broken <= 1'b1;
      end
      if (op_abort) broken <= 1'b1;
      if (wr_push && full) broken <= 1'b1;
    end
  end
endmodule
