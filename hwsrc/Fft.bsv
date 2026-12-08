package Fft;

import Vector::*;
import ConfigReg::*;
import RegIf::*;
import FftRegs::*;

typedef struct {
  Bool ifft;
} FftCfg;

interface FftIfc#(numeric type aw, numeric type dw, numeric type points);
  interface RegIf#(aw, dw) regs;
  (* always_ready *) method Bool irq;
endinterface

function Tuple2#(Int#(32), Int#(32)) twiddle32(Bit#(5) k32);
  // Q14 twiddle cos/sin for angle 2*pi*k32/32
  Int#(32) c = 0; Int#(32) s = 0;
  case (k32)
    5'd0:  begin c = 16384; s = 0; end
    5'd1:  begin c = 16069; s = -3196; end
    5'd2:  begin c = 15137; s = -6270; end
    5'd3:  begin c = 13623; s = -9102; end
    5'd4:  begin c = 11585; s = -11585; end
    5'd5:  begin c = 9102;  s = -13623; end
    5'd6:  begin c = 6270;  s = -15137; end
    5'd7:  begin c = 3196;  s = -16069; end
    5'd8:  begin c = 0;     s = -16384; end
    5'd9:  begin c = -3196; s = -16069; end
    5'd10: begin c = -6270; s = -15137; end
    5'd11: begin c = -9102; s = -13623; end
    5'd12: begin c = -11585; s = -11585; end
    5'd13: begin c = -13623; s = -9102; end
    5'd14: begin c = -15137; s = -6270; end
    5'd15: begin c = -16069; s = -3196; end
    5'd16: begin c = -16384; s = 0; end
    5'd17: begin c = -16069; s = 3196; end
    5'd18: begin c = -15137; s = 6270; end
    5'd19: begin c = -13623; s = 9102; end
    5'd20: begin c = -11585; s = 11585; end
    5'd21: begin c = -9102;  s = 13623; end
    5'd22: begin c = -6270;  s = 15137; end
    5'd23: begin c = -3196;  s = 16069; end
    5'd24: begin c = 0;      s = 16384; end
    5'd25: begin c = 3196;   s = 16069; end
    5'd26: begin c = 6270;   s = 15137; end
    5'd27: begin c = 9102;   s = 13623; end
    5'd28: begin c = 11585;  s = 11585; end
    5'd29: begin c = 13623;  s = 9102; end
    5'd30: begin c = 15137;  s = 6270; end
    default: begin c = 16069; s = 3196; end
  endcase
  return tuple2(c, s);
endfunction

module mkFft#(FftCfg cfg)(FftIfc#(aw, dw, points))
    provisos (Mul#(TDiv#(dw, 8), 8, dw), Add#(_a, 8, aw), Add#(_w0, 32, dw));

  FftRegsIfc#(aw, dw) r <- mkFftRegs;

  Integer nPts = valueOf(points);
  Integer angScale = 32 / nPts;
  Vector#(points, Reg#(Int#(32))) inRe  <- replicateM(mkConfigReg(0));
  Vector#(points, Reg#(Int#(32))) inIm  <- replicateM(mkConfigReg(0));
  Vector#(points, Reg#(Int#(32))) outRe <- replicateM(mkConfigReg(0));
  Vector#(points, Reg#(Int#(32))) outIm <- replicateM(mkConfigReg(0));

  Reg#(Bit#(6))  kR     <- mkConfigReg(0);
  Reg#(Bit#(6))  jR     <- mkConfigReg(0);
  Reg#(Int#(32)) accReR <- mkConfigReg(0);
  Reg#(Int#(32)) accImR <- mkConfigReg(0);
  Reg#(Bool)     invR   <- mkConfigReg(False);
  Reg#(Bool)     busyR  <- mkConfigReg(False);
  Reg#(Bool)     doneR  <- mkConfigReg(False);

  Reg#(Bool)     cmdP[2] <- mkCReg(2, False);
  Reg#(Bit#(8))  cmdV[2] <- mkCReg(2, 0);

  Int#(32) rdRe = 0;
  Int#(32) rdIm = 0;
  for (Integer i = 0; i < nPts; i = i + 1) begin
    if (r.idx == fromInteger(i)) begin
      rdRe = outRe[i];
      rdIm = outIm[i];
    end
  end

  (* no_implicit_conditions, fire_when_enabled *)
  rule drive_regs;
    Bit#(16) np16 = fromInteger(nPts);
    r.arch_id_in(32'h0600_0071);
    r.cap_in({ 15'b0, pack(cfg.ifft), np16 });
    r.version_in(32'h0001_0000);
    r.re_out_in(pack(rdRe));
    r.im_out_in(pack(rdIm));
    r.sts_in({ 30'b0, pack(doneR), pack(busyR) });
  endrule

  rule step_fft;
    if (busyR) begin
      Int#(32) xr = 0; Int#(32) xi = 0;
      for (Integer i = 0; i < nPts; i = i + 1) begin
        if (jR == fromInteger(i)) begin
          xr = inRe[i]; xi = inIm[i];
        end
      end
      Bit#(10) prod = zeroExtend(kR) * zeroExtend(jR);
      Bit#(5) twIdx = truncate((prod * fromInteger(angScale)) & 10'h1F);
      let tw = twiddle32(twIdx);
      Int#(32) c = tpl_1(tw);
      Int#(32) s = invR ? (-tpl_2(tw)) : tpl_2(tw);
      Int#(32) tr = (xr * c - xi * s) >> 14;
      Int#(32) ti = (xr * s + xi * c) >> 14;
      Int#(32) nxRe = accReR + tr;
      Int#(32) nxIm = accImR + ti;
      if (jR + 1 >= fromInteger(nPts)) begin
        Int#(32) finR = invR ? (nxRe / fromInteger(nPts)) : nxRe;
        Int#(32) finI = invR ? (nxIm / fromInteger(nPts)) : nxIm;
        for (Integer i = 0; i < nPts; i = i + 1) begin
          if (kR == fromInteger(i)) begin
            outRe[i] <= finR; outIm[i] <= finI;
          end
        end
        accReR <= 0; accImR <= 0; jR <= 0;
        if (kR + 1 >= fromInteger(nPts)) begin
          busyR <= False; doneR <= True;
        end else begin
          kR <= kR + 1;
        end
      end else begin
        accReR <= nxRe; accImR <= nxIm;
        jR <= jR + 1;
      end
    end else if (cmdP[0]) begin
      cmdP[0] <= False;
      invR   <= (cmdV[0] == 8'h2 && cfg.ifft);
      kR     <= 0; jR <= 0; accReR <= 0; accImR <= 0;
      busyR  <= True; doneR <= False;
    end
  endrule

  interface RegIf regs;
    method ActionValue#(RegRsp#(dw)) access(RegReq#(aw, dw) req);
      Bit#(8) a = truncate(req.addr);
      if (req.write && r.ctrl[0] == 1'b1) begin
        Bit#(32) v = truncate(req.wdata);
        if (a == 8'h08) begin
          for (Integer i = 0; i < nPts; i = i + 1)
            if (r.idx == fromInteger(i)) inRe[i] <= unpack(v);
        end else if (a == 8'h0C) begin
          for (Integer i = 0; i < nPts; i = i + 1)
            if (r.idx == fromInteger(i)) inIm[i] <= unpack(v);
        end else if (a == 8'h10 && v[7:0] != 0) begin
          cmdP[1] <= True;
          cmdV[1] <= v[7:0];
        end
      end
      let rsp <- r.regs.access(req);
      return rsp;
    endmethod
  endinterface

  method Bool irq = doneR && (r.ctrl[1] == 1'b1);
endmodule

endpackage
