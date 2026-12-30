//-----------------------------------------------------------------------------
// pcie_scr_func.vh -- PCIe 数据扰码 LFSR 的单符号步进函数（Verilog-2001）
//
// 依据: PCI Express Base Spec 2.0  4.2.3 (Data Scrambling) 及 Appendix C.1
//       的规范性并行参考实现 (scramble_byte / unscramble_byte)。
//
// 用法: 在模块体内 `include 本文件，然后调用 pcie_scr_step(lfsr)。
//       收发两个方向的扰码/解扰函数完全相同 (Appendix C 注明)。
//
// 返回值 {lfsr_next[23:8], mask[23:16]}:
//   mask[i] = 与数据 bit i 异或的扰码位，等于 LFSR 推进前 bit(15-i)
//             (Appendix C: scrambit[i] ^= bit[15-i])
//   lfsr_next = LFSR 串行推进 8 步后的状态 (Appendix C: bit_out[])
//
// 注意: COM / SKP 的特殊处理(复位为 FFFFh / 不推进)不在此函数内，
//       由调用者按 Spec 4.2.3 的规则处理。
//
// 说明: 上述并行式等价于 Galois 型 LFSR 的 8 次串行单步 (已用代数方法验证:
//       并行映射的 8192 次幂即单步, 8*8192 = 1 mod 65535):
//           b0'  = b15
//           b3'  = b2 ^ b15 ;  b4' = b3 ^ b15 ;  b5' = b4 ^ b15
//           bn'  = b(n-1)     (其余位)
//       每个串行步先取 b15 与数据位异或、再推进。所以 mask[0]=b15, mask[1]=b14 ...
//       COM 后 LFSR=FFFFh 时, 第一个数据字节的扰码掩码为 FFh, 即链路上的
//       逻辑空闲以 "FF 17 C0 14 B2 E7 ..." 起始 (可在波形上直接辨认)。
//-----------------------------------------------------------------------------
function [23:0] pcie_scr_step;
    input [15:0] lfsr;      // 当前 LFSR 状态, bit i 即 Appendix C 中的 bit[i]
    reg   [15:0] n;
    begin
        n[ 0] = lfsr[ 8];
        n[ 1] = lfsr[ 9];
        n[ 2] = lfsr[10];
        n[ 3] = lfsr[11] ^ lfsr[ 8];
        n[ 4] = lfsr[12] ^ lfsr[ 9] ^ lfsr[ 8];
        n[ 5] = lfsr[13] ^ lfsr[10] ^ lfsr[ 9] ^ lfsr[ 8];
        n[ 6] = lfsr[14] ^ lfsr[11] ^ lfsr[10] ^ lfsr[ 9];
        n[ 7] = lfsr[15] ^ lfsr[12] ^ lfsr[11] ^ lfsr[10];
        n[ 8] = lfsr[ 0] ^ lfsr[13] ^ lfsr[12] ^ lfsr[11];
        n[ 9] = lfsr[ 1] ^ lfsr[14] ^ lfsr[13] ^ lfsr[12];
        n[10] = lfsr[ 2] ^ lfsr[15] ^ lfsr[14] ^ lfsr[13];
        n[11] = lfsr[ 3] ^ lfsr[15] ^ lfsr[14];
        n[12] = lfsr[ 4] ^ lfsr[15];
        n[13] = lfsr[ 5];
        n[14] = lfsr[ 6];
        n[15] = lfsr[ 7];
        pcie_scr_step = {n, lfsr[8], lfsr[9], lfsr[10], lfsr[11],
                            lfsr[12], lfsr[13], lfsr[14], lfsr[15]};
    end
endfunction
