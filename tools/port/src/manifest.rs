// SPDX-License-Identifier: Apache-2.0
//! What Cargo says about the source's crates.

use crate::Outcome;
use serde_json::Value;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::process::Command;

pub struct Target {
    pub name: String,
    pub kind: String,
    /// Inside the crate's folder.
    pub path: String,
}

pub struct Package {
    /// As Cargo spells it, which is also the name of its folder.
    pub name: String,
    pub description: String,
    pub edition: String,
    pub folder: PathBuf,
    pub targets: Vec<Target>,
    pub deps: Vec<Dependency>,
    /// Each feature with what it turns on elsewhere.
    pub features: BTreeMap<String, Vec<String>>,
}

#[derive(Clone)]
pub struct Dependency {
    pub name: String,
    pub is_dev: bool,
    pub features: Vec<String>,
}

impl Package {
    pub fn library(&self) -> Option<&Target> {
        self.targets.iter().find(|target| target.kind == "lib")
    }
}

pub fn crate_name(package: &str) -> String {
    package.replace('-', "_")
}

fn text(value: &Value) -> String {
    value.as_str().unwrap_or_default().to_owned()
}

fn list(value: &Value) -> &[Value] {
    value.as_array().map_or(&[], Vec::as_slice)
}

pub fn packages(source: &Path) -> Outcome<BTreeMap<String, Package>> {
    let output = Command::new("cargo")
        .args(["metadata", "--no-deps", "--format-version", "1", "--locked"])
        .current_dir(source)
        .output()
        .map_err(|error| format!("cargo metadata: {error}"))?;
    if !output.status.success() {
        return Err(format!("cargo metadata: {}", String::from_utf8_lossy(&output.stderr)));
    }
    let metadata: Value = serde_json::from_slice(&output.stdout).map_err(|e| e.to_string())?;
    let mut packages = BTreeMap::new();
    for package in list(&metadata["packages"]) {
        let manifest = PathBuf::from(text(&package["manifest_path"]));
        let folder = manifest.parent().map(Path::to_path_buf).unwrap_or_default();
        let mut targets = Vec::new();
        for target in list(&package["targets"]) {
            let path = PathBuf::from(text(&target["src_path"]));
            targets.push(Target {
                name: text(&target["name"]),
                kind: list(&target["kind"]).first().map(text).unwrap_or_default(),
                path: path
                    .strip_prefix(&folder)
                    .map_err(|_| format!("{} is outside its crate", path.display()))?
                    .to_string_lossy()
                    .into_owned(),
            });
        }
        targets.sort_by(|a, b| (&a.kind, &a.name).cmp(&(&b.kind, &b.name)));
        let deps = list(&package["dependencies"])
            .iter()
            .map(|dep| Dependency {
                name: text(&dep["name"]),
                is_dev: dep["kind"].as_str() == Some("dev"),
                features: list(&dep["features"]).iter().map(text).collect(),
            })
            .collect();
        let name = text(&package["name"]);
        let turned_on = |(name, others): (&String, _)| (name.clone(), list(others).iter().map(text).collect());
        let features = package["features"].as_object().map_or_else(BTreeMap::new, |map| map.iter().map(turned_on).collect());
        packages.insert(
            name.clone(),
            Package {
                name,
                description: text(&package["description"]),
                edition: text(&package["edition"]),
                folder,
                targets,
                deps,
                features,
            },
        );
    }
    Ok(packages)
}
