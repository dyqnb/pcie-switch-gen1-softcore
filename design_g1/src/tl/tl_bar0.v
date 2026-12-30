`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// tl_bar0.v -- BAR0 用户寄存器组 (演示实现, 可综合)
//
// 16×32bit 寄存器, 字寻址 (BAR0 空间 64B)。上电填演示图案。
// 存储实现: **标准分布式 RAM (LUTRAM) 模板** —— 同步写 + 同步读,
//   * 读数据比读地址晚 1 拍 (rdata 为寄存输出), tl_cfg 侧已按 1 拍取数适配
//   * 数组无复位 (RAM 无复位端), 初值用 initial 块 (综合映射为 INIT)
// 真实用户逻辑替换: tl_cfg 的 bar0_* 端口即用户接口 --
//   bar0_we/bar0_addr/bar0_wdata = 主机 MemWr (1 拍脉冲)
//   bar0_rdata = 同步读, 供 tl_cfg MemRd->CplD 取数
//-----------------------------------------------------------------------------
module tl_bar0 (
    input  wire        clk,
    input  wire        rst_n,         // 仅用于写使能门控 (数组本身无复位)
    input  wire [9:0]  addr,          // 字地址 (BAR0 偏移[11:2])
    input  wire        we,
    input  wire [3:0]  wbe,           // 字节写使能 (FirstBE)
    input  wire [31:0] wdata,
    output reg  [31:0] rdata          // 同步读 (addr 后 1 拍有效)
);
    (* ram_style = "distributed" *) reg [31:0] mem [0:15];

    integer i;
    initial begin
        for (i = 0; i < 16; i = i + 1)
            mem[i] = 32'hDEAD_0000 + i;      // 演示图案, 便于确认读写通路
    end

    // 标准简单双口 RAM 模板: 同步写(按字节使能) + 同步读 (不可加复位/异步读)
    always @(posedge clk) begin
        if (we && rst_n) begin
            if (wbe[0]) mem[addr[3:0]][7:0]   <= wdata[7:0];
            if (wbe[1]) mem[addr[3:0]][15:8]  <= wdata[15:8];
            if (wbe[2]) mem[addr[3:0]][23:16] <= wdata[23:16];
            if (wbe[3]) mem[addr[3:0]][31:24] <= wdata[31:24];
        end
        rdata <= mem[addr[3:0]];
    end

endmodule
