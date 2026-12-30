`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// dl_top.v -- DLL 发送通道复用器 (P3, 可综合)
//
// 仲裁优先级 (Spec: FC 初始化 > ACK/NAK > TLP; UpdateFC 同 ACK 级):
//   fc (dl_fc: InitFC/UpdateFC) > ack (dl_rx) > tlp (dl_tx: TLP/重放)
//
// 与 frame_enc 的握手: 属主期间 dl_vld=1, frame_enc 每消费一拍脉冲 dl_adv,
// mux 把 dl_adv 转给当前属主; 属主以 last 标记末拍, mux 在 dl_adv && last
// 时当拍撤销 dl_vld (防止 frame_enc 多消费), 并清除属主。
// 节拍奇偶 (tag) 握手: frame_enc 仅在 tag 变化时消费, 生产者 2 拍更新符号。
//-----------------------------------------------------------------------------
module dl_top (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        link_up,
    input  wire        in_recovery,
    // -> frame_enc
    output wire        dl_vld,
    output wire [7:0]  dl_sym_a,
    output wire        dl_k_a,
    output wire [7:0]  dl_sym_b,
    output wire        dl_k_b,
    output wire        dl_tag,
    input  wire        dl_adv,
    // dl_fc
    input  wire        fc_req,
    input  wire [7:0]  fc_sym_a,
    input  wire        fc_k_a,
    input  wire [7:0]  fc_sym_b,
    input  wire        fc_k_b,
    input  wire        fc_last,
    input  wire        fc_tag,
    output wire        fc_grant,
    output wire        fc_adv,
    // dl_rx (ACK/NAK)
    input  wire        ack_req,
    input  wire [7:0]  ack_sym_a,
    input  wire        ack_k_a,
    input  wire [7:0]  ack_sym_b,
    input  wire        ack_k_b,
    input  wire        ack_last,
    input  wire        ack_tag,
    output wire        ack_grant,
    output wire        ack_adv,
    // dl_tx
    input  wire        tlp_req,
    input  wire [7:0]  tlp_sym_a,
    input  wire        tlp_k_a,
    input  wire [7:0]  tlp_sym_b,
    input  wire        tlp_k_b,
    input  wire        tlp_last,
    input  wire        tlp_tag,
    output wire        tlp_grant,
    output wire        tlp_adv
);
    localparam [1:0] O_NONE = 2'd0, O_FC = 2'd1, O_ACK = 2'd2, O_TLP = 2'd3;

    reg [1:0] owner;

    wire owner_last = (owner == O_FC)  ? fc_last  :
                      (owner == O_ACK) ? ack_last :
                      (owner == O_TLP) ? tlp_last : 1'b0;
    wire frame_end  = dl_adv && owner_last;
    wire pick_fc    = (owner == O_NONE) && link_up && fc_req;
    wire pick_ack   = (owner == O_NONE) && link_up && !fc_req && ack_req;
    wire pick_tlp   = (owner == O_NONE) && link_up && !fc_req && !ack_req && tlp_req;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            owner <= O_NONE;
        end else if (!link_up || in_recovery) begin
            owner <= O_NONE;
        end else begin
            if (frame_end || owner == O_NONE) begin
                if (pick_fc)       owner <= O_FC;
                else if (pick_ack) owner <= O_ACK;
                else if (pick_tlp) owner <= O_TLP;
                else               owner <= O_NONE;
            end
        end
    end

    // frame_end 当拍即撤销 vld (防止 frame_enc 多消费)
    assign dl_vld = link_up && !in_recovery && (owner != O_NONE) && !frame_end;

    assign dl_sym_a = (owner == O_FC)  ? fc_sym_a  :
                      (owner == O_ACK) ? ack_sym_a :
                      (owner == O_TLP) ? tlp_sym_a : 8'h00;   // E34
    assign dl_k_a   = (owner == O_FC)  ? fc_k_a    :
                      (owner == O_ACK) ? ack_k_a   :
                      (owner == O_TLP) ? tlp_k_a   : 1'b0;    // E34
    assign dl_sym_b = (owner == O_FC)  ? fc_sym_b  :
                      (owner == O_ACK) ? ack_sym_b :
                      (owner == O_TLP) ? tlp_sym_b : 8'h00;   // E34
    assign dl_k_b   = (owner == O_FC)  ? fc_k_b    :
                      (owner == O_ACK) ? ack_k_b   :
                      (owner == O_TLP) ? tlp_k_b   : 1'b0;    // E34
    assign dl_tag   = (owner == O_FC)  ? fc_tag    :
                      (owner == O_ACK) ? ack_tag  : tlp_tag;

    assign fc_grant  = (owner == O_FC);
    assign ack_grant = (owner == O_ACK);
    assign tlp_grant = (owner == O_TLP);
    assign fc_adv    = dl_adv && (owner == O_FC);
    assign ack_adv   = dl_adv && (owner == O_ACK);
    assign tlp_adv   = dl_adv && (owner == O_TLP);

endmodule
