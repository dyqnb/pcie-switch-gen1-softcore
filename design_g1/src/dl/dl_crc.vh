//-----------------------------------------------------------------------------
// dl_crc.vh -- DLL 层 CRC 函数 (可综合)
//   crc16_dllp : DLLP CRC16, LSB-first poly 0xD008, seed FFFF, 结果取反
//                输入 48bit (6 字节, byte0 在 [7:0]), 输出 16bit (直接填 CRC 字段,
//                传输时低字节在前)
//   crc32_byte : LCRC32 增量字节步进, poly 0xEDB88320 (04C11DB7 位反转), seed FFFF
//                最终值取反后即为 LCRC 字段 (LSB-first 传输)
//-----------------------------------------------------------------------------
function [15:0] crc16_dllp;
    input [31:0] d;                     // d[7:0]=byte0(type) .. d[31:24]=byte3
    reg [15:0] c;
    integer i, j;
    begin
        c = 16'hFFFF;
        for (i = 0; i < 4; i = i + 1) begin
            for (j = 0; j < 8; j = j + 1) begin
                if ((c[0] ^ d[i*8 + j])) c = {1'b0, c[15:1]} ^ 16'hD008;
                else                     c = {1'b0, c[15:1]};
            end
        end
        crc16_dllp = ~c;
    end
endfunction

function [31:0] crc32_byte;
    input [31:0] c;                     // 上一步 CRC (移位寄存器原始值, 未取反)
    input [7:0]  d;                     // 数据字节 (bit0 先处理)
    integer j;
    reg b;
    begin
        for (j = 0; j < 8; j = j + 1) begin
            b = c[0] ^ d[j];
            c = {1'b0, c[31:1]};        // 右移 (LSB-first, 无回卷)
            if (b) c = c ^ 32'hEDB88320;
        end
        crc32_byte = c;
    end
endfunction
