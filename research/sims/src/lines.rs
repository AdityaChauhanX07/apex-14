//! Reading back the lines that `experiment` writes.

/// the numbers of `"name":[...]` in a line, with nothing for a failed run
pub fn list(line: &str, name: &str) -> Vec<Option<f64>> {
    let start = line.find(&format!("\"{name}\":[")).unwrap() + name.len() + 3;
    let mut depth = 0;
    let end = line[start..].find(|c| {
        depth += (c == '[') as i32 - (c == ']') as i32;
        depth == 0
    });
    let inside = line[start..start + end.unwrap()].replace(['[', ']'], "");
    inside.split(',').map(|x| x.parse().ok()).collect()
}
pub fn word(line: &str, name: &str) -> String {
    let start = line.find(&format!("\"{name}\":\"")).unwrap() + name.len() + 4;
    line[start..start + line[start..].find('"').unwrap()].to_string()
}
pub fn head(line: &str) -> String {
    line.split(',').take(2).collect()
}
