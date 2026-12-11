// OAM subsystem: DLP_TX / DLP_RX client for DLP id 0 (5.5, 5.6).
module dll_oam
  import dll_pkg::*;
(
  input  logic        clk,
  input  logic        rst_n,
  input  logic        is_root,
  // configuration values reported in Self-Announce
  input  logic [15:0] dllcfg1,
  input  logic [15:0] dllcfg2,
  input  logic [15:0] vendor_id,
  input  logic [15:0] device_id,
  input  logic [1:0]  tx_stype [N_DLP],
  input  logic [4:0]  def_tgt,
  input  logic [47:0] ptb_time,
  // DLP_RX bus (shared)
  input  logic        rx_start,
  input  logic [5:0]  rx_id,
  input  rx_kind_e    rx_kind,
  input  logic [47:0] rx_hdr,
  input  logic        rx_pstat,
  input  logic        rx_valid,
  input  logic [7:0]  rx_data,
  input  logic        rx_last,
  // DLP_TX bus (shared), id 0 client
  input  logic        slot_req,
  input  logic [5:0]  slot_id,
  output logic        tx_resp_valid,
  output tx_kind_e    tx_resp_kind,
  output logic [4:0]  tx_oam_tgt,
  output logic [4:0]  tx_oam_pkt,
  output logic        tx_oam_nd,
  output logic [4:0]  tx_oam_tgts [3],
  output logic        tx_pl_valid,
  output logic [7:0]  tx_pl_data,
  output logic        tx_pl_last,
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
  // root host side
  input  logic        host_cmd_valid,
  input  cmd_t        host_cmd,
  output logic        host_cmd_ready,
  input  logic        host_nd_start,
  input  logic [4:0]  host_nd_free_id,
  input  logic [4:0]  host_nd_tgt1,
  output logic        host_rsp_valid,
  output logic [47:0] host_rsp_cad,
  output logic [4:0]  host_rsp_node,
  // controller side
  input  logic        ctl_resp_valid,
  input  logic [47:0] ctl_resp_cad,
  output logic        ctl_resp_ready,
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
  output logic [3:0]  ev_oam
);
  // response FIFO
  logic        rf_push, rf_full, rf_pop, rf_empty;
  logic [47:0] rf_din, rf_head;
  logic [$clog2(RESP_DEPTH):0] rf_cnt;
  oam_fifo #(.W(48), .DEPTH(RESP_DEPTH)) u_resp (
    .clk, .rst_n, .flush(1'b0), .push(rf_push), .din(rf_din), .full(rf_full),
    .pop(rf_pop), .dout(rf_head), .empty(rf_empty), .count(rf_cnt));

  // command FIFO
  logic         cf_push, cf_full, cf_pop, cf_empty;
  cmd_t         cf_din, cf_head;
  logic [$clog2(CMD_DEPTH):0] cf_cnt;
  oam_fifo #(.W(CMD_W), .DEPTH(CMD_DEPTH)) u_cmd (
    .clk, .rst_n, .flush(1'b0), .push(cf_push), .din(cf_din), .full(cf_full),
    .pop(cf_pop), .dout(cf_head), .empty(cf_empty), .count(cf_cnt));

  // LongAtom
  logic        op_longatom, op_abort, op_clear, la_open, la_broken, la_wr_push, la_rd_pop, la_rd_empty;
  logic [4:0]  op_cnt;
  logic [39:0] la_wr_data, la_rd_data;
  oam_longatom u_la (
    .clk, .rst_n, .op_longatom, .op_cnt, .op_abort, .op_clear, .open(la_open), .broken(la_broken),
    .wr_push(la_wr_push), .wr_data(la_wr_data), .rd_pop(la_rd_pop), .rd_data(la_rd_data),
    .rd_empty(la_rd_empty));

  // enumeration
  logic        sa_start, sa_pending, sa_cad_valid, sa_cad_last, sa_pop, sa_frame_end;
  logic [31:0] sa_frame_id;
  logic [47:0] sa_cad;
  logic        nd_busy, nd_push_valid, nd_push_ready;
  cmd_t        nd_push;
  oam_enum u_enum (
    .clk, .rst_n, .sa_start, .dllcfg1, .dllcfg2, .vendor_id, .device_id, .tx_stype,
    .sa_pending, .sa_frame_id, .sa_cad_valid, .sa_cad, .sa_cad_last, .sa_pop, .sa_frame_end,
    .nd_start(host_nd_start), .nd_free_id(host_nd_free_id), .nd_tgt1(host_nd_tgt1),
    .nd_busy, .nd_push_valid, .nd_push, .nd_push_ready);

  // push arbitration
  logic        rx_resp_push;
  logic [47:0] rx_resp_cad;
  assign rf_push        = rx_resp_push | (ctl_resp_valid && !rx_resp_push);
  assign rf_din         = rx_resp_push ? rx_resp_cad : ctl_resp_cad;
  assign ctl_resp_ready = !rx_resp_push && !rf_full;

  assign nd_push_ready  = !cf_full;
  assign cf_push        = nd_push_valid ? !cf_full : (host_cmd_valid && !cf_full);
  assign cf_din         = nd_push_valid ? nd_push : host_cmd;
  assign host_cmd_ready = !nd_push_valid && !cf_full;

  oam_rx u_rx (
    .clk, .rst_n, .is_root, .rx_start, .rx_id, .rx_kind, .rx_hdr, .rx_pstat, .rx_valid, .rx_data, .rx_last,
    .reg_rd, .reg_wr, .reg_domain, .reg_dlp, .reg_addr, .reg_wdata, .reg_ack, .reg_rdata, .reg_status,
    .reg_busy,
    .resp_push(rx_resp_push), .resp_cad(rx_resp_cad), .resp_full(rf_full),
    .op_longatom, .op_cnt, .op_abort, .op_clear, .la_open, .la_broken, .la_wr_push, .la_wr_data,
    .la_rd_pop, .la_rd_data, .la_rd_empty,
    .host_rsp_valid, .host_rsp_cad, .host_rsp_node,
    .sa_start, .nid_wr, .nid_val, .tdd_start, .ctl_line_wr, .ctl_line_min, .ctl_line_max,
    .ls_evt_valid, .ls_evt_cmd, .ls_evt_data, .ls_evt_node, .ev_oam);

  oam_tx u_tx (
    .clk, .rst_n, .is_root, .slot_req, .slot_id,
    .resp_valid(tx_resp_valid), .resp_kind(tx_resp_kind), .oam_tgt(tx_oam_tgt), .oam_pkt(tx_oam_pkt),
    .oam_nd(tx_oam_nd), .oam_tgts(tx_oam_tgts),
    .pl_valid(tx_pl_valid), .pl_data(tx_pl_data), .pl_last(tx_pl_last),
    .resp_empty(rf_empty), .resp_head(rf_head), .resp_pop(rf_pop),
    .cmd_empty(cf_empty), .cmd_head(cf_head), .cmd_pop(cf_pop),
    .sa_pending, .sa_cad_valid, .sa_cad, .sa_cad_last, .sa_pop, .sa_frame_end, .sa_frame_id,
    .def_tgt, .ptb_time);

  logic unused_ok;
  assign unused_ok = &{1'b0, nd_busy, rf_cnt, cf_cnt};
endmodule
