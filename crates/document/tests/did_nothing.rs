//! A feature that changes nothing says so, and one that does something doesn't, whether or not it leaves a face of its own.

use coreshape_document::*;

fn op(text: &str) -> Op {
    read_op(&json::parse(text).unwrap(), &[]).unwrap_or_else(|e| panic!("{text}: {e}"))
}

/// The notes of a document's last feature.
fn notes(features: &[&str]) -> Vec<String> {
    let mut doc = Document::new();
    for f in features {
        doc.add(op(f)).unwrap();
    }
    let o = doc.rebuild(None);
    assert_eq!(o.failed, None, "{:?}", o.steps);
    // Saying it again from what was kept says the same.
    let again = doc.rebuild(None);
    assert_eq!(o.steps.last().unwrap().notes, again.steps.last().unwrap().notes);
    o.steps.last().unwrap().notes.clone()
}

const BLOCK: &str = r#"{"type":"solid","shape":"box","dx":60,"dy":20,"dz":10}"#;

fn part(mode: &str, size: [f64; 3], at: [f64; 3]) -> String {
    format!(r#"{{"type":"solid","shape":"box","dx":{},"dy":{},"dz":{},"at":{{"origin":{at:?}}},"mode":"{mode}"}}"#, size[0], size[1], size[2])
}

#[test]
fn cuts_and_adds() {
    let says = |f: String, what: &str| {
        let n = notes(&[BLOCK, &f]);
        assert!(n.len() == 1 && n[0].contains("changed nothing") && n[0].contains(what), "{f}: {n:?}");
    };
    says(part("remove", [5.0; 3], [100.0, 0.0, 0.0]), "there's nothing where it removes");
    // Against the block's side, but not in it.
    says(part("remove", [5.0; 3], [60.0, 0.0, 0.0]), "there's nothing where it removes");
    says(part("add", [5.0; 3], [10.0, 10.0, 2.0]), "was there already");
    says(part("intersect", [80.0, 40.0, 30.0], [-5.0, -5.0, -5.0]), "inside what it keeps");
    for f in [
        // Flush with the end, all over it, so that every face left is the block's own.
        part("remove", [10.0, 20.0, 10.0], [50.0, 0.0, 0.0]),
        part("remove", [30.0, 40.0, 30.0], [50.0, -5.0, -5.0]),
        part("add", [10.0, 20.0, 10.0], [60.0, 0.0, 0.0]),
        part("add", [5.0; 3], [100.0, 0.0, 0.0]),
        part("intersect", [30.0, 40.0, 30.0], [-5.0, -5.0, -5.0]),
        // A hollow, which moves no corner there was.
        part("remove", [5.0; 3], [10.0, 10.0, 2.0]),
    ] {
        assert_eq!(notes(&[BLOCK, &f]), Vec::<String>::new(), "{f}");
    }
}

#[test]
fn copies_of_a_cut_where_there_is_nothing() {
    let cut = part("remove", [4.0, 4.0, 4.0], [48.0, 8.0, 6.0]);
    let copies = |of: &str, spacing: f64, count: u32| notes(&[BLOCK, of, &format!(r#"{{"type":"pattern","of":[2],"direction":[1,0,0],"count":{count},"spacing":{spacing}}}"#)]);
    assert_eq!(copies(&cut, -10.0, 4), Vec::<String>::new());
    // At 56, up to the end of the block, then at 64 and 72.
    let n = copies(&cut, 8.0, 4);
    assert!(n.len() == 1 && n[0].contains("copies 2, 3 of f2"), "{n:?}");
    let n = copies(&cut, 20.0, 2);
    assert!(n.len() == 1 && n[0].contains("it changed nothing"), "{n:?}");
    // Each takes the block's end off flush, and leaves no face.
    let end = part("remove", [5.0, 20.0, 10.0], [55.0, 0.0, 0.0]);
    assert_eq!(copies(&end, -5.0, 3), Vec::<String>::new());
    // Mirrored about its own middle, it cuts where it has already cut.
    let n = notes(&[BLOCK, &cut, r#"{"type":"mirror","of":[2],"plane":{"point":[50,0,0],"normal":[1,0,0]}}"#]);
    assert!(n.len() == 1 && n[0].contains("it changed nothing"), "{n:?}");
}
