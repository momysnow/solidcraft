//! Tests of the small XML tree reader (#2566, #3640): attributes are kept
//! with their entities decoded, a repeated attribute refuses, and a
//! document type or entity declaration refuses by name.
//!
//! Provenance: our own tests over the W3C XML 1.0 well-formedness rules.

use crate::xml::{parse_xml, MAX_XML_DEPTH};

#[test]
fn attributes_are_kept_in_order_with_entities_decoded() {
    let root = parse_xml(r#"<robot name="m&amp;1"><link name='base' kind="a&lt;b"/></robot>"#).expect("reads");
    assert_eq!(root.attr("name"), Some("m&1"));
    let link = root.child("link").expect("a link child");
    assert_eq!(link.attrs, [("name".to_owned(), "base".to_owned()), ("kind".to_owned(), "a<b".to_owned())]);
    assert_eq!(link.attr("kind"), Some("a<b"));
    assert_eq!(link.attr("missing"), None);
}

#[test]
fn a_repeated_attribute_refuses_by_name() {
    let why = parse_xml(r#"<link name="a" name="b"/>"#).expect_err("a repeated attribute refuses");
    assert!(why.contains("name") && why.contains("<link>") && why.contains("two times"), "{why}");
}

#[test]
fn a_document_type_or_entity_declaration_refuses_by_name() {
    let doctype = "<?xml version=\"1.0\"?>\n<!DOCTYPE robot [<!ENTITY a \"b\">]>\n<robot/>";
    let why = parse_xml(doctype).expect_err("a DOCTYPE refuses");
    assert!(why.contains("<!DOCTYPE") && why.contains("refused"), "{why}");
    let why = parse_xml("<robot><!ENTITY a \"b\"></robot>").expect_err("an ENTITY refuses");
    assert!(why.contains("<!ENTITY") && why.contains("refused"), "{why}");
}

#[test]
fn the_nesting_limit_still_holds() {
    let deep = |n: usize| format!("{}{}", "<a>".repeat(n), "</a>".repeat(n));
    parse_xml(&deep(MAX_XML_DEPTH)).expect("the limit itself reads");
    let why = parse_xml(&deep(MAX_XML_DEPTH + 1)).expect_err("one more refuses");
    assert!(why.contains("nesting"), "{why}");
}
