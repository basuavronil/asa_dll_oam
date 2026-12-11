// Enumeration helper (5.5.4).
//  * Non-root: after StartEnum, generates the Return CADs of a Self-Announce (DLLconfig1/2, VendorID,
//    DeviceID, then the stream type of every enabled DLP), spread over as many frames as needed.
//  * Root: turns a Node-Discover request into a command entry (extended header, one StartEnum CAD).
module oam_enum
  import dll_pkg::*;
(
  input  logic              clk,
  input  logic              rst_n,
  // non-root Self-Announce generator
  input  logic              sa_start,          // StartEnum executed
  input  logic [15:0]       dllcfg1,
  input  logic [15:0]       dllcfg2,
  input  logic [15:0]       vendor_id,
  input  logic [15:0]       device_id,
  input  logic [1:0]        tx_stype [N_DLP],
  output logic              sa_pending,
  output logic [31:0]       sa_frame_id,
  output logic              sa_cad_valid,
  output logic [47:0]       sa_cad,
  output logic              sa_cad_last,
  input  logic              sa_pop,            // CAD consumed by the frame builder
  input  logic              sa_frame_end,      // one Self-Announce frame was sent
  // root Node-Discover request
  input  logic              nd_start,
  input  logic [4:0]        nd_free_id,
  input  logic [4:0]        nd_tgt1,
  output logic              nd_busy,
  output logic              nd_push_valid,
  output cmd_t              nd_push,
  input  logic              nd_push_ready
);
  // ---------------- Self-Announce CAD generator ----------------
  logic [7:0] cur;            // 0..3 fixed registers, 4+i = stream type of DLP i
  logic       cur_v;
  logic [7:0] nxt;            // first valid cursor after `cur`
  logic       nxt_v;

  function automatic logic [47:0] ret_cad(input logic [2:0] dom, input logic [5:0] dlp,
                                          input logic [14:0] addr, input logic [15:0] val);
    return {val[7:0], val[15:8], addr[7:0], dlp[0], addr[14:8], dom, dlp[5:1], 1'b0, CMD_RETURN};
  endfunction

  always_comb begin
    cur_v = 1'b0; nxt_v = 1'b0; nxt = '0;
    if (cur < 8'd4) cur_v = 1'b1;
    else if (cur < 8'(4 + N_DLP)) cur_v = (tx_stype[6'(cur - 8'd4)] != 2'd0);
    // next valid cursor strictly after cur
    for (int j = 4 + N_DLP - 1; j >= 0; j--) begin
      if (8'(j) > cur) begin
        if (j < 4 || tx_stype[6'(j - 4)] != 2'd0) begin nxt_v = 1'b1; nxt = 8'(j); end
      end
    end
    // current cursor entry (skip over disabled DLPs by the producer: cursor always parked on a valid one)
    case (cur)
      8'd0: sa_cad = ret_cad(DOM_DLL, 6'd0, A_DLLCFG1, dllcfg1);
      8'd1: sa_cad = ret_cad(DOM_DLL, 6'd0, A_DLLCFG2, dllcfg2);
      8'd2: sa_cad = ret_cad(DOM_DLL, 6'd0, A_VENDOR,  vendor_id);
      8'd3: sa_cad = ret_cad(DOM_DLL, 6'd0, A_DEVICE,  device_id);
      default: sa_cad = ret_cad(DOM_TXP, 6'(cur - 8'd4), P_STYPE, {14'd0, tx_stype[6'(cur - 8'd4)]});
    endcase
  end
  assign sa_cad_valid = sa_pending && cur_v;
  assign sa_cad_last  = !nxt_v;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      sa_pending <= 1'b0; cur <= '0; sa_frame_id <= '0;
    end else begin
      if (sa_start) begin sa_pending <= 1'b1; cur <= '0; sa_frame_id <= '0; end
      else begin
        if (sa_pop) begin
          if (nxt_v) cur <= nxt; else sa_pending <= 1'b0;
        end
        if (sa_frame_end) sa_frame_id <= sa_frame_id + 32'd1;
      end
    end
  end

  // ---------------- root Node-Discover entry ----------------
  assign nd_busy = nd_push_valid;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) nd_push_valid <= 1'b0;
    else if (nd_start && !nd_push_valid) nd_push_valid <= 1'b1;
    else if (nd_push_valid && nd_push_ready) nd_push_valid <= 1'b0;
  end
  logic [4:0] nd_free_q, nd_tgt1_q;
  always_ff @(posedge clk) if (nd_start && !nd_push_valid) begin nd_free_q <= nd_free_id; nd_tgt1_q <= nd_tgt1; end
  always_comb begin
    nd_push        = '0;
    nd_push.target = 5'd0;
    nd_push.nd     = 1'b1;
    nd_push.tgt1   = nd_tgt1_q;
    nd_push.len    = 4'd6;
    nd_push.cad    = {48'd0, 8'(nd_free_q), 32'd0, 1'b0, CMD_STARTENUM};   // StartEnum: freeNodeID in byte 5
  end
endmodule
