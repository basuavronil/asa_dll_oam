// OAM receive path: frame capture (ping-pong), frame-ID check, CAD walker and CAD executor
// (5.5.1 - 5.5.3). One CAD is processed at a time; register accesses use the DLL register bus.
// CAD layout: see dll_pkg::mk_cad.  A CAD whose command byte is 0 ends the frame's CAD list.
/* verilator lint_off UNUSEDSIGNAL */
module oam_rx
  import dll_pkg::*;
(
  input  logic        clk,
  input  logic        rst_n,
  input  logic        is_root,
  // DLP_RX shared bus (id 0 / OAM only)
  input  logic        rx_start,
  input  logic [5:0]  rx_id,
  input  rx_kind_e    rx_kind,
  input  logic [47:0] rx_hdr,
  input  logic        rx_pstat,
  input  logic        rx_valid,
  input  logic [7:0]  rx_data,
  input  logic        rx_last,
  // register bus master
  output logic        reg_rd,
  output logic        reg_wr,
  output logic [2:0]  reg_domain,
  output logic [5:0]  reg_dlp,
  output logic [14:0] reg_addr,
  output logic [15:0] reg_wdata,
  input  logic        reg_ack,
  input  logic [15:0] reg_rdata,
  input  logic [1:0]  reg_status,
  output logic        reg_busy,
  // response CADs
  output logic        resp_push,
  output logic [47:0] resp_cad,
  input  logic        resp_full,
  // LongAtom buffer
  output logic        op_longatom,
  output logic [4:0]  op_cnt,
  output logic        op_abort,
  output logic        op_clear,
  input  logic        la_open,
  input  logic        la_broken,
  output logic        la_wr_push,
  output logic [39:0] la_wr_data,
  output logic        la_rd_pop,
  input  logic [39:0] la_rd_data,
  input  logic        la_rd_empty,
  // responses seen by the root
  output logic        host_rsp_valid,
  output logic [47:0] host_rsp_cad,
  output logic [4:0]  host_rsp_node,
  // enumeration, TDD and Light Sleep events
  output logic        sa_start,
  output logic        nid_wr,
  output logic [4:0]  nid_val,
  output logic        tdd_start,
  output logic        ctl_line_wr,
  output logic [15:0] ctl_line_min,
  output logic [15:0] ctl_line_max,
  output logic        ls_evt_valid,
  output logic [6:0]  ls_evt_cmd,
  output logic [39:0] ls_evt_data,
  output logic [4:0]  ls_evt_node,
  // events {payload/CAD decode, missing frame ID, duplicate frame ID, header decode}
  output logic [3:0]  ev_oam
);
  localparam int NCAD = 27;

  // ---------------- capture (ping-pong) ----------------
  logic [7:0] fmem [2][OAM_BYTES];
  logic       csel, cap_en;
  logic [7:0] cidx;
  logic [4:0] cap_sender;
  logic       cap_ext, cap_err;

  // ---------------- processing ----------------
  typedef enum logic [3:0] { P_IDLE, P_CHK, P_SCAN, P_FETCH, P_DEC, P_RD_REQ, P_RD_WAIT,
                             P_WR_REQ, P_WR_WAIT, P_CL_POP, P_CL_REQ, P_CL_WAIT, P_NEXT, P_FIN } st_e;
  st_e        st;
  logic       psel, pbusy;
  logic [4:0] p_sender;
  logic       p_ext, p_err, disc, saw_la, pre_la;
  logic [4:0] ci;
  logic [47:0] cur;
  logic [31:0] exp_id [32];
  logic [31:0] exp_vld;

  // fields of the current CAD
  logic [6:0]  c_cmd;
  logic [2:0]  c_dom;
  logic [5:0]  c_dlp;
  logic [14:0] c_addr;
  logic [15:0] c_data;
  assign c_cmd  = cur[6:0];
  assign c_dom  = cur[15:13];
  assign c_dlp  = {cur[12:8], cur[23]};
  assign c_addr = {cur[22:16], cur[31:24]};
  assign c_data = {cur[39:32], cur[47:40]};

  // frame header, CAD byte-0 helpers (read from the processed buffer)
  logic [31:0] fid;
  logic [6:0]  scan_b0;
  logic [7:0]  cad_base;
  assign cad_base = 8'(OAM_HDR) + 8'(ci) * 8'd6;
  assign fid      = {fmem[psel][3], fmem[psel][2], fmem[psel][1], fmem[psel][0]};
  assign scan_b0  = fmem[psel][cad_base][6:0];

  // replay entry (LongAtom buffer head)
  logic [2:0]  r_dom;
  logic [5:0]  r_dlp;
  logic [14:0] r_addr;
  logic [15:0] r_data;
  assign {r_dom, r_dlp, r_addr, r_data} = la_rd_data;

  function automatic logic [7:0] wr_code(input logic [1:0] s);
    case (s)
      RS_OK:   return WA_OK;
      RS_NOADDR: return WA_NOADDR;
      default: return WA_RO;
    endcase
  endfunction

  logic        fdiff_neg;
  logic [31:0] fdiff;
  logic [4:0]  idx;
  assign idx   = p_sender;
  assign fdiff = fid - exp_id[idx];
  assign fdiff_neg = fdiff[31];

  // ---------------- combinational pulse / request outputs ----------------
  always_comb begin
    reg_rd = 1'b0; reg_wr = 1'b0; reg_domain = c_dom; reg_dlp = c_dlp; reg_addr = c_addr;
    reg_wdata = c_data;
    resp_push = 1'b0; resp_cad = '0;
    op_longatom = 1'b0; op_cnt = cur[44:40]; op_abort = 1'b0; op_clear = 1'b0;
    la_wr_push = 1'b0; la_wr_data = {c_dom, c_dlp, c_addr, c_data}; la_rd_pop = 1'b0;
    host_rsp_valid = 1'b0; host_rsp_cad = cur; host_rsp_node = p_sender;
    sa_start = 1'b0; nid_wr = 1'b0; nid_val = cur[44:40];
    tdd_start = 1'b0; ctl_line_wr = 1'b0;
    ctl_line_min = {cur[31:24], cur[23:16]}; ctl_line_max = {cur[47:40], cur[39:32]};
    ls_evt_valid = 1'b0; ls_evt_cmd = c_cmd; ls_evt_data = cur[47:8]; ls_evt_node = p_sender;
    ev_oam = 4'd0;
    reg_busy = (st == P_RD_REQ) || (st == P_RD_WAIT) || (st == P_WR_REQ) || (st == P_WR_WAIT)
            || (st == P_CL_REQ) || (st == P_CL_WAIT);

    case (st)
      P_CHK: if (p_err) ev_oam[0] = 1'b1;
             else if (!p_ext && exp_vld[idx] && fid != exp_id[idx]) begin
               if (fdiff_neg) ev_oam[1] = 1'b1; else ev_oam[2] = 1'b1;
             end
      P_DEC: begin
        case (c_cmd)
          CMD_LONGATOM: op_longatom = 1'b1;
          CMD_WRITE: if (la_open || pre_la) la_wr_push = 1'b1;
          CMD_STARTENUM: if (!is_root) begin nid_wr = 1'b1; sa_start = 1'b1; end
          CMD_STARTTDD: begin tdd_start = 1'b1; ctl_line_wr = 1'b1; end
          CMD_LSANNOUNCE, CMD_LSCONFIRM, CMD_LSDENY, CMD_LSSLEEP: ls_evt_valid = 1'b1;
          CMD_RETURN, CMD_READERR, CMD_WRITEACK: host_rsp_valid = is_root;
          CMD_READ, CMD_LONGATOMCLOSE: ;
          default: ev_oam[3] = 1'b1;
        endcase
      end
      P_RD_REQ: begin reg_rd = 1'b1; end
      P_RD_WAIT: if (reg_ack) begin
        resp_push = 1'b1;
        if (reg_status == RS_OK) resp_cad = mk_cad(CMD_RETURN, c_dom, c_dlp, c_addr, reg_rdata);
        else resp_cad = mk_cad(CMD_READERR, c_dom, c_dlp, c_addr,
                               {8'd0, (reg_status == RS_NOADDR) ? RE_NOADDR : RE_DENIED});
      end
      P_WR_REQ: reg_wr = 1'b1;
      P_WR_WAIT: if (reg_ack) begin
        resp_push = 1'b1;
        resp_cad = mk_cad(CMD_WRITEACK, c_dom, c_dlp, c_addr, {8'd0, wr_code(reg_status)});
      end
      P_CL_POP: if (!la_rd_empty && la_broken) begin
        la_rd_pop = 1'b1; resp_push = 1'b1;
        resp_cad = mk_cad(CMD_WRITEACK, r_dom, r_dlp, r_addr, {8'd0, WA_FAIL});
      end
      P_CL_REQ: begin
        reg_wr = 1'b1; reg_domain = r_dom; reg_dlp = r_dlp; reg_addr = r_addr; reg_wdata = r_data;
      end
      P_CL_WAIT: if (reg_ack) begin
        la_rd_pop = 1'b1; resp_push = 1'b1;
        resp_cad = mk_cad(CMD_WRITEACK, r_dom, r_dlp, r_addr, {8'd0, wr_code(reg_status)});
      end
      P_FIN: op_abort = la_open && (disc || !saw_la);
      default: ;
    endcase
    if (st == P_CL_POP && la_rd_empty) op_clear = 1'b1;
    if (resp_push && resp_full) ev_oam[3] = 1'b1;
  end

  // ---------------- sequential ----------------
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      csel <= 1'b0; cap_en <= 1'b0; cidx <= '0; cap_sender <= '0; cap_ext <= 1'b0; cap_err <= 1'b0;
      st <= P_IDLE; psel <= 1'b0; pbusy <= 1'b0; p_sender <= '0; p_ext <= 1'b0; p_err <= 1'b0;
      disc <= 1'b0; saw_la <= 1'b0; pre_la <= 1'b0; ci <= '0; cur <= '0; exp_vld <= '0;
    end else begin
      // ---- capture ----
      if (rx_start && rx_id == 6'd0 && rx_kind == RK_OAM) begin
        cap_en <= 1'b1; cidx <= '0;
        cap_sender <= rx_hdr[6:2]; cap_ext <= rx_hdr[0]; cap_err <= rx_pstat;
      end
      if (cap_en && rx_valid) begin
        if (cidx < 8'(OAM_BYTES)) fmem[csel][cidx] <= rx_data;
        cidx <= cidx + 8'd1;
        if (rx_last) begin
          cap_en <= 1'b0; csel <= ~csel;
          if (!pbusy) begin
            psel <= csel; pbusy <= 1'b1; st <= P_CHK;
            p_sender <= cap_sender; p_ext <= cap_ext; p_err <= cap_err;
            disc <= 1'b0; saw_la <= 1'b0; pre_la <= 1'b0; ci <= '0;
          end
        end
      end

      // ---- processing ----
      case (st)
        P_CHK: begin
          if (p_err) begin disc <= 1'b1; st <= P_FIN; end
          else if (p_ext) st <= P_SCAN;
          else if (!exp_vld[idx]) begin exp_vld[idx] <= 1'b1; exp_id[idx] <= fid + 32'd1; st <= P_SCAN; end
          else if (fid == exp_id[idx]) begin exp_id[idx] <= fid + 32'd1; st <= P_SCAN; end
          else if (!fdiff_neg) begin exp_id[idx] <= fid + 32'd1; st <= P_SCAN; end   // missing frame(s)
          else begin disc <= 1'b1; st <= P_FIN; end                                   // duplicate
        end
        P_SCAN: begin
          if (scan_b0 == CMD_LONGATOM) begin saw_la <= 1'b1; pre_la <= 1'b1; end
          if (scan_b0 == 7'd0 || ci == 5'(NCAD - 1)) begin ci <= '0; st <= P_FETCH; end
          else ci <= ci + 5'd1;
        end
        P_FETCH: begin
          for (int b = 0; b < 6; b++) cur[8*b +: 8] <= fmem[psel][cad_base + 8'(b)];
          st <= P_DEC;
        end
        P_DEC: begin
          st <= P_NEXT;
          case (c_cmd)
            7'd0: st <= P_FIN;
            CMD_READ: st <= P_RD_REQ;
            CMD_WRITE: if (!(la_open || pre_la)) st <= P_WR_REQ;
            CMD_LONGATOMCLOSE: begin pre_la <= 1'b0; st <= P_CL_POP; end
            default: ;
          endcase
        end
        P_RD_REQ:  st <= P_RD_WAIT;
        P_RD_WAIT: if (reg_ack) st <= P_NEXT;
        P_WR_REQ:  st <= P_WR_WAIT;
        P_WR_WAIT: if (reg_ack) st <= P_NEXT;
        P_CL_POP: begin
          if (la_rd_empty) st <= P_NEXT;
          else if (!la_broken) st <= P_CL_REQ;
        end
        P_CL_REQ:  st <= P_CL_WAIT;
        P_CL_WAIT: if (reg_ack) st <= P_CL_POP;
        P_NEXT: begin
          if (ci == 5'(NCAD - 1)) st <= P_FIN;
          else begin ci <= ci + 5'd1; st <= P_FETCH; end
        end
        P_FIN: begin st <= P_IDLE; pbusy <= 1'b0; end
        default: ;
      endcase
    end
  end
endmodule
/* verilator lint_on UNUSEDSIGNAL */
