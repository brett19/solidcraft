//! IGES 5.3 export: each body's solids as manifold solid B-reps (186, with their voids) and its
//! sheets as open shells (514 form 2), written by scx's IGES writer ([`scx_iges::write_bodies`]),
//! whose geometry is the STEP writer's, exact. Body names are written; colours are not (scx's
//! writer carries none yet).

use crate::{ExportBody, KernelError, Result, StepHeader};

/// IGES text (5.3, millimetres) for bodies.
pub fn iges_export_bodies(bodies: &[ExportBody], header: &StepHeader) -> Result<String> {
    let mut breps = Vec::with_capacity(bodies.len());
    for eb in bodies {
        eb.body.require_brep("IGES export")?;
        breps.push(eb.body.scx()?);
    }
    let list: Vec<scx_iges::Body> = bodies.iter().zip(&breps).map(|(eb, b)| scx_iges::Body { name: &eb.name, body: b }).collect();
    let file_name = scx_p21::FileName {
        name: header.file_name.clone(),
        time_stamp: header.time_stamp.clone(),
        author: vec![header.author.clone()],
        organization: vec![header.organization.clone()],
        preprocessor_version: "SolidCraft".into(),
        originating_system: "SolidCraft".into(),
        ..scx_p21::FileName::default()
    };
    let opts = scx_iges::WriteOptions::default().with_file_name(file_name);
    crate::scx::with_cx(|cx| scx_iges::write_bodies(&list, &opts, cx)).map_err(|e| match e {
        scx_iges::IgesError::Nothing => KernelError::Invalid("nothing to export".into()),
        e => KernelError::Failed(format!("IGES export: {e}")),
    })
}
