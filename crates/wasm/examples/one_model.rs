//! Builds one demo at given slider values and says what came out. Usage: one_model <model id> <value> <value> ...
use coreshape::*;
use coreshape_wasm::models;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let values: Vec<f64> = args[1..].iter().map(|x| x.parse().unwrap()).collect();
    let m = models::catalog().into_iter().find(|m| m.id == args[0]).expect("a model with that id");
    let variant = m.variant(&values);
    let mut doc = m.document(variant);
    m.apply(&mut doc, &values);
    let o = doc.rebuild(None);
    for (i, s) in o.steps.iter().enumerate() {
        println!("step {i} {}: {:?}", s.name, s.state);
    }
    if let Some(b) = &o.body {
        println!("volume {:.9} valid {:?} faces {}", mass_properties(b).volume, validate(b).err(), b.faces.len());
    }
}
