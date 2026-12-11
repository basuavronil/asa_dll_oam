// OAM transmit path: builds OAM frames and answers DLP_TX id 0 (5.5.1, 5.6.1.4).
// Frame header (24 bytes): bytes 0-3 frame ID (LE), byte 4 bit 0 = more CADs follow,
// bytes 6-11 local PTB time (LE), all other header bytes zero.  CADs follow, 6 bytes each.
// Sources: root -> command FIFO, non-root -> Self-Announce generator first, then response FIFO.
module oam_tx
  import dll_pkg::*;
(
  input  logic        clk,
  input  logic        rst_n,
  input  logic        is_root,
  // DLP_TX
  input  logic        slot_req,
  input  logic [5:0]  slot_id,
  output logic        resp_valid,
  output tx_kind_e    resp_kind,
  output logic [4:0]  oam_tgt,
  output logic [4:0]  oam_pkt,
  output logic        oam_nd,
  output logic [4:0]  oam_tgts [3],
  output logic        pl_valid,
  output logic [7:0]  pl_data,
  output logic        pl_last,
  // sources
  input  logic        resp_empty,
  input  logic [47:0] resp_head,
  output logic        resp_pop,
  input  logic        cmd_empty,
  input  cmd_t        cmd_head,
  output logic        cmd_pop,
  input  logic        sa_pending,
  input  logic        sa_cad_valid,
  input  logic [47:0] sa_cad,
  input  logic        sa_cad_last,
  output logic        sa_pop,
  output logic        sa_frame_end,
  input  logic [31:0] sa_frame_id,
  input  logic [4:0]  def_tgt,
  input  logic [47:0] ptb_time
);
  localparam int NCAD = 27;
  typedef enum logic [2:0] { B_IDLE, B_ADD, B_READY, T_STREAM } st_e;
  st_e st;

  logic [47:0] cads [NCAD];
  logic [5:0]  n;
  logic [1:0]  mode;                  // 1 response, 2 Self-Announce, 3 root command
  logic [4:0]  ftgt, ftgt1;
  logic        fnd;
  logic [31:0] fid, txfid;
  logic [4:0]  opkt;
  logic        slot_q;
  logic [7:0]  idx;
  logic [4:0]  cadi;
  logic [2:0]  cb;
  logic        fin_add;               // leave B_ADD this cycle
  logic [2:0]  ncad_head;

  assign ncad_head = (cmd_head.len > 4'd6) ? 3'd2 : 3'd1;
  assign oam_tgt   = ftgt;
  assign oam_nd    = fnd;
  assign oam_tgts[0] = ftgt1;
  assign oam_tgts[1] = '0;
  assign oam_tgts[2] = '0;
  assign oam_pkt   = opkt;

  // ---------------- DLP_TX reply ----------------
  assign resp_valid = slot_q;
  assign resp_kind  = (st == B_READY) ? K_OAM : K_YIELD;

  // ---------------- payload byte ----------------
  logic more;
  always_comb begin
    more = 1'b0;
    case (mode)
      2'd1: more = !resp_empty;
      2'd2: more = sa_pending;
      2'd3: more = !cmd_empty;
      default: more = 1'b0;
    endcase
    pl_valid = (st == T_STREAM);
    pl_last  = (st == T_STREAM) && (idx == 8'(OAM_BYTES - 1));
    pl_data  = 8'd0;
    if (idx < 8'(OAM_HDR)) begin
      if (idx < 8'd4)                          pl_data = fid[8*idx[1:0] +: 8];
      else if (idx == 8'd4)                    pl_data = {7'd0, more};
      else if (idx >= 8'd6 && idx < 8'd12)     pl_data = ptb_time[8*(idx[2:0] - 3'd6) +: 8];
    end else if ({1'b0, cadi} < n) pl_data = cads[cadi][8*cb +: 8];
  end

  // ---------------- builder ----------------
  always_comb begin
    resp_pop = 1'b0; cmd_pop = 1'b0; sa_pop = 1'b0; sa_frame_end = 1'b0; fin_add = 1'b0;
    if (st == B_ADD) begin
      case (mode)
        2'd1: if (!resp_empty && n < 6'(NCAD)) resp_pop = 1'b1; else fin_add = 1'b1;
        2'd2: if (sa_cad_valid && n < 6'(NCAD)) begin
                sa_pop = 1'b1; if (sa_cad_last) fin_add = 1'b1;
              end else fin_add = 1'b1;
        2'd3: if (!cmd_empty && (n + 6'(ncad_head) <= 6'(NCAD)) &&
                  (n == 6'd0 || (cmd_head.target == ftgt && cmd_head.nd == fnd && cmd_head.tgt1 == ftgt1)))
                cmd_pop = 1'b1;
              else fin_add = 1'b1;
        default: fin_add = 1'b1;
      endcase
      if (fin_add && mode == 2'd2 && n != 6'd0) sa_frame_end = 1'b1;
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      st <= B_IDLE; n <= '0; mode <= '0; ftgt <= '0; ftgt1 <= '0; fnd <= 1'b0; fid <= '0;
      txfid <= '0; opkt <= '0; slot_q <= 1'b0; idx <= '0; cadi <= '0; cb <= '0;
    end else begin
      slot_q <= slot_req && (slot_id == 6'd0);
      case (st)
        B_IDLE: begin
          n <= '0;
          if (is_root) begin
            if (!cmd_empty) begin mode <= 2'd3; ftgt <= cmd_head.target; fnd <= cmd_head.nd;
                                  ftgt1 <= cmd_head.tgt1; st <= B_ADD; end
          end else if (sa_pending && sa_cad_valid) begin
            mode <= 2'd2; ftgt <= ROOT_NODE_ID; fnd <= 1'b1; ftgt1 <= '0; st <= B_ADD;
          end else if (!resp_empty) begin
            mode <= 2'd1; ftgt <= def_tgt; fnd <= 1'b0; ftgt1 <= '0; st <= B_ADD;
          end
        end
        B_ADD: begin
          if (resp_pop) begin cads[n[4:0]] <= resp_head; n <= n + 6'd1; end
          if (sa_pop)   begin cads[n[4:0]] <= sa_cad;    n <= n + 6'd1; end
          if (cmd_pop) begin
            cads[n[4:0]] <= cmd_head.cad[47:0];
            if (ncad_head == 3'd2) cads[n[4:0] + 5'd1] <= cmd_head.cad[95:48];
            n <= n + 6'(ncad_head);
          end
          if (fin_add || (sa_pop && sa_cad_last)) begin
            fid <= (mode == 2'd2) ? sa_frame_id : txfid;
            st <= (n != 6'd0 || sa_pop) ? B_READY : B_IDLE;
          end
        end
        B_READY: if (slot_q) begin
          idx <= '0; cadi <= '0; cb <= '0; st <= T_STREAM;
        end
        T_STREAM: begin
          idx <= idx + 8'd1;
          if (idx >= 8'(OAM_HDR)) begin
            if (cb == 3'd5) begin cb <= '0; cadi <= cadi + 5'd1; end else cb <= cb + 3'd1;
          end
          if (idx == 8'(OAM_BYTES - 1)) begin
            st <= B_IDLE; opkt <= opkt + 5'd1;
            if (mode != 2'd2) txfid <= txfid + 32'd1;
          end
        end
        default: st <= B_IDLE;
      endcase
    end
  end
endmodule
