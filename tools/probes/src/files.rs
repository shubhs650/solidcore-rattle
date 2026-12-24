//! Reading and writing files, standard input, arguments, the environment, time
use std::io::{BufRead, BufReader, BufWriter, Read, Write};
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let path = std::env::temp_dir().join(format!("probe-{}", std::process::id()));
    {
        let mut out = BufWriter::new(std::fs::File::create(&path)?);
        for i in 0..3 { writeln!(out, "line {i}")?; }
        out.flush()?;
    }
    println!("{:?}", BufReader::new(std::fs::File::open(&path)?).lines().collect::<Result<Vec<_>, _>>()?);
    println!("{} {}", std::fs::read_to_string(&path)?.len(), path.extension().is_none());
    std::fs::remove_file(&path)?;
    println!("{:?}", std::fs::read(&path).map_err(|e| e.kind()));
    println!("{} {:?}", std::env::args().count(), std::env::var("NO_SUCH_NAME").is_err());
    let start = std::time::Instant::now();
    println!("{}", start.elapsed().as_secs_f64() < 5.0);
    let mut nothing = Vec::new();
    std::io::stdin().read_to_end(&mut nothing)?;
    println!("{}", nothing.len());
    Ok(())
}
