//! Printable checkerboard target.

/// Checkerboard used by `calibrate`: `cols` x `rows` squares, so (cols-1) x (rows-1) inner corners.
#[derive(Debug, Clone, Copy)]
pub struct Board {
    pub cols: usize,
    pub rows: usize,
    pub square_mm: f64,
}

impl Default for Board {
    /// 10 x 7 squares of 25 mm (9 x 6 inner corners) fits A4 landscape with margins.
    fn default() -> Self {
        Board { cols: 10, rows: 7, square_mm: 25.0 }
    }
}

impl Board {
    pub fn inner_corners(&self) -> (usize, usize) {
        (self.cols - 1, self.rows - 1)
    }

    /// A4 landscape SVG with physical units, board centered, white quiet zone around it.
    pub fn to_svg(&self) -> String {
        let (pw, ph) = (297.0, 210.0);
        let (bw, bh) = (self.cols as f64 * self.square_mm, self.rows as f64 * self.square_mm);
        let (x0, y0) = ((pw - bw) / 2.0, (ph - bh) / 2.0);
        let mut s = format!(
            "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{pw}mm\" height=\"{ph}mm\" viewBox=\"0 0 {pw} {ph}\">\n\
             <rect width=\"{pw}\" height=\"{ph}\" fill=\"#fff\"/>\n"
        );
        for r in 0..self.rows {
            for c in 0..self.cols {
                if (r + c) % 2 == 0 {
                    s += &format!(
                        "<rect x=\"{:.3}\" y=\"{:.3}\" width=\"{sq}\" height=\"{sq}\" fill=\"#000\"/>\n",
                        x0 + c as f64 * self.square_mm,
                        y0 + r as f64 * self.square_mm,
                        sq = self.square_mm
                    );
                }
            }
        }
        // 50 mm ruler to verify print scale
        let ry = ph - 8.0;
        s += &format!(
            "<line x1=\"{x0}\" y1=\"{ry}\" x2=\"{}\" y2=\"{ry}\" stroke=\"#000\" stroke-width=\"0.4\"/>\n\
             <text x=\"{}\" y=\"{}\" font-size=\"3.5\" font-family=\"sans-serif\">must measure exactly 50 mm — {}x{} squares of {} mm</text>\n",
            x0 + 50.0,
            x0 + 53.0,
            ry + 1.2,
            self.cols,
            self.rows,
            self.square_mm
        );
        s += "</svg>\n";
        s
    }
}
