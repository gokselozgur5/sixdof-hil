use sixdof_demo::export::render_html;

#[test]
fn recording_text_cannot_end_its_script_element() {
    let template = include_str!("../assets/viewer.html");
    let page = render_html(r#"{"scenario":"</script><b>"}"#);
    let closers = |text: &str| text.matches("</script>").count();
    assert_eq!(closers(&page), closers(template));
    assert!(page.contains(r"\u003c/script>"));
    assert!(!page.contains("__SIXDOF_RECORDING__"));
}
