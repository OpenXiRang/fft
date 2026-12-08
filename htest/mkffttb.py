"""FFT behavioral testbench: DC impulse constant transform verification and IRQ."""
import json
import pathlib
import sys

out = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else ".").resolve()
out.mkdir(parents=True, exist_ok=True)
cfg = json.loads(sys.argv[2]) if len(sys.argv) > 2 else {}
label = cfg.get("label", "")
k = cfg.get("knobs") or {}
pts = int(k.get("points", 16))
ifft = bool(k.get("ifft", True))

(out / f"Fft{label}Tb.bsv").write_text(f'''package Fft{label}Tb;

import ConfigReg::*;
import RegIf::*;
import Fft::*;

(* synthesize *)
module mkFft{label}Tb(Empty);
  FftIfc#(8, 32, {pts}) dut <- mkFft(FftCfg {{ ifft: {str(ifft).title()} }});
  Reg#(Bit#(12)) cyc <- mkConfigReg(0);
  Reg#(Bool) bad <- mkReg(False);
  Reg#(Bool) irqObs <- mkConfigReg(False);

  rule tick;
    cyc <= cyc + 1;
    if (cyc > 1800) begin $display("TIMEOUT"); $finish(1); end
  endrule

  rule obs_irq;
    irqObs <= dut.irq;
  endrule

  rule run;
    Bool failNow = False;
    case (cyc)
      1: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h00, write: True, wdata: 32'h3, wstrb: 4'hF }});
      end
      2: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h04, write: True, wdata: 32'd0, wstrb: 4'hF }}); // bin 0 impulse=100
      end
      3: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h08, write: True, wdata: 32'd100, wstrb: 4'hF }});
      end
      4: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h10, write: True, wdata: 32'h1, wstrb: 4'hF }});
      end
      1200: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h04, write: True, wdata: 32'd3, wstrb: 4'hF }});
      end
      1201: begin
        let re <- dut.regs.access(RegReq {{ addr: 8'h14, write: False, wdata: 0, wstrb: 4'hF }});
        let im <- dut.regs.access(RegReq {{ addr: 8'h18, write: False, wdata: 0, wstrb: 4'hF }});
        if (!irqObs || re.rdata != 32'd100 || im.rdata != 0) begin
          $display("FAIL fft impulse bin3 re=%0d im=%0d irq=%b", re.rdata, im.rdata, irqObs);
          failNow = True;
        end
        if (bad || failNow) $finish(1);
        $display("PASS FftTb");
        $finish(0);
      end
    endcase
    if (failNow) bad <= True;
  endrule
endmodule

endpackage
''', encoding="utf-8")
