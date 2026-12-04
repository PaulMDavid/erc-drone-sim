//! Minimal STL reader: only the bounding box, to locate a mesh (binary and ASCII STL).

use std::path::Path;

/// Axis-aligned bounding box centre of an STL file, in the file's units.
pub fn bbox_centre(path: &Path) -> anyhow::Result<[f64; 3]> {
    let bytes = std::fs::read(path)?;
    let vertices = if is_ascii(&bytes) { ascii_vertices(&bytes)? } else { binary_vertices(&bytes)? };
    anyhow::ensure!(!vertices.is_empty(), "{}: no vertices", path.display());
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for v in &vertices {
        for k in 0..3 {
            lo[k] = lo[k].min(v[k]);
            hi[k] = hi[k].max(v[k]);
        }
    }
    Ok([0, 1, 2].map(|k| f64::midpoint(lo[k], hi[k])))
}

fn is_ascii(bytes: &[u8]) -> bool {
    bytes.starts_with(b"solid") && bytes.windows(5).take(1024).any(|w| w == b"facet")
}

/// 80-byte header, u32 triangle count, then 50 bytes per triangle (normal, 3 vertices, attribute).
fn binary_vertices(bytes: &[u8]) -> anyhow::Result<Vec<[f64; 3]>> {
    anyhow::ensure!(bytes.len() >= 84, "binary STL too short");
    let count = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as usize;
    anyhow::ensure!(bytes.len() >= 84 + 50 * count, "binary STL truncated");
    let f32_at = |o: usize| f64::from(f32::from_le_bytes([bytes[o], bytes[o + 1], bytes[o + 2], bytes[o + 3]]));
    Ok((0..count)
        .flat_map(|t| (0..3).map(move |v| 84 + 50 * t + 12 + 12 * v))
        .map(|o| [f32_at(o), f32_at(o + 4), f32_at(o + 8)])
        .collect())
}

fn ascii_vertices(bytes: &[u8]) -> anyhow::Result<Vec<[f64; 3]>> {
    let text = std::str::from_utf8(bytes)?;
    text.lines()
        .filter_map(|l| l.trim().strip_prefix("vertex"))
        .map(|rest| {
            let n: Vec<f64> = rest.split_whitespace().map(str::parse).collect::<Result<_, _>>()?;
            anyhow::ensure!(n.len() == 3, "vertex needs 3 numbers");
            Ok([n[0], n[1], n[2]])
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ascii_centre() {
        let dir = std::env::temp_dir().join(format!("stl_test_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("tri.stl");
        std::fs::write(
            &path,
            "solid t\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 2 0 0\nvertex 0 4 6\nendloop\nendfacet\nendsolid t\n",
        )
        .unwrap();
        assert_eq!(bbox_centre(&path).unwrap(), [1.0, 2.0, 3.0]);
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn binary_centre() {
        let mut b = vec![0u8; 80];
        b.extend(1u32.to_le_bytes());
        b.extend([0u8; 12]);
        for v in [[0.0f32, 0.0, 0.0], [2.0, 0.0, 0.0], [0.0, 4.0, 6.0]] {
            for c in v {
                b.extend(c.to_le_bytes());
            }
        }
        b.extend([0u8; 2]);
        assert_eq!(binary_vertices(&b).unwrap().len(), 3);
    }
}
