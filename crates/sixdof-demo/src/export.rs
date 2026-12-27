//! Text exports of a recording: the viewer page and the GNSS table.
use crate::record::Recording;

const TEMPLATE: &str = include_str!("../assets/viewer.html");

/// The viewer page with the recording embedded; no `<` of the data survives.
pub fn render_html(recording_json: &str) -> String {
    let data = recording_json.replace('<', "\\u003c");
    TEMPLATE.replace("__SIXDOF_RECORDING__", &data)
}

/// One line per GNSS epoch; a missing fix leaves its fields empty.
pub fn gnss_csv(recording: &Recording) -> String {
    let mut csv = String::from(
        "t_ns,status,truth_n_m,truth_e_m,truth_d_m,gnss_n_m,gnss_e_m,gnss_d_m,\
         offset_n_m,offset_e_m,offset_d_m\n",
    );
    let join = |v: [f64; 3]| format!("{},{},{}", v[0], v[1], v[2]);
    for row in &recording.gnss {
        let truth = join(row.truth_pos_ned);
        let fix = row.pos_ned.map_or_else(|| ",,".to_owned(), join);
        let offset = join(row.offset_ned);
        let (t_ns, status) = (row.t_ns, row.status);
        csv += &format!("{t_ns},{status},{truth},{fix},{offset}\n");
    }
    csv
}
