use std::{
    collections::{BTreeMap, BTreeSet},
    fs,
    path::{Path, PathBuf},
};

use anyhow::{Context, Result, anyhow, bail};
use clap::{Args, Parser, Subcommand};
use reqwest::blocking::Client;
use ron::{Options, extensions::Extensions};
use serde::{Deserialize, Serialize};
use toml::Value;

#[derive(Debug, Parser)]
#[command(author, version, about)]
struct Cli {
    #[command(subcommand)]
    command: Commands,
}

#[derive(Debug, Subcommand)]
enum Commands {
    Generate(GenerateArgs),
}

#[derive(Debug, Args)]
struct GenerateArgs {
    #[arg(long, default_value = "catalog/index.ron")]
    index: PathBuf,
    #[arg(long, default_value = "catalog/generated")]
    output_dir: PathBuf,
    #[arg(long)]
    local_root: Option<PathBuf>,
}

#[derive(Debug, Deserialize)]
struct CatalogIndex {
    version: u32,
    #[serde(default)]
    defaults: CatalogDefaults,
    entries: Vec<CatalogIndexEntry>,
}

#[derive(Debug, Default, Deserialize)]
struct CatalogDefaults {
    github_repo: Option<String>,
    github_rev: Option<String>,
}

#[derive(Debug, Deserialize)]
struct CatalogIndexEntry {
    name: String,
    source: CatalogSource,
    #[serde(default)]
    overrides: CatalogOverrides,
    visual_attribution: Option<VisualAttribution>,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
struct VisualAttribution {
    creator: String,
    source_url: String,
    license: String,
    license_url: String,
}

#[derive(Debug, Deserialize)]
enum CatalogSource {
    CratesIo {
        crate_name: String,
        version: Option<String>,
    },
    GitHub {
        repo: Option<String>,
        rev: Option<String>,
        path: String,
    },
    GitLab {
        repo: String,
        rev: String,
        path: String,
    },
}

#[derive(Clone, Copy)]
enum GitHost {
    GitHub,
    GitLab,
}

#[derive(Debug, Clone, Default, Deserialize)]
struct CatalogOverrides {
    description: Option<String>,
    keywords: Option<Vec<String>>,
    categories: Option<Vec<String>>,
    repository: Option<String>,
    homepage: Option<String>,
    license: Option<String>,
    kind: Option<String>,
    domains: Option<Vec<String>>,
    environments: Option<Vec<String>>,
    host_os: Option<Vec<String>>,
    embedded_targets: Option<Vec<String>>,
    #[serde(default)]
    allow_missing_copper_metadata: bool,
}

#[derive(Debug, Clone, Default, Deserialize)]
struct CopperMetadataPartial {
    kind: Option<String>,
    domains: Option<Vec<String>>,
    environments: Option<Vec<String>>,
    host_os: Option<Vec<String>>,
    embedded_targets: Option<Vec<String>>,
}

#[derive(Debug, Clone, Serialize)]
struct CopperMetadataResolved {
    kind: String,
    domains: Vec<String>,
    environments: Vec<String>,
    host_os: Vec<String>,
    embedded_targets: Vec<String>,
}

#[derive(Debug, Clone, Serialize)]
struct ResolvedCatalogSource {
    source_type: String,
    repo: Option<String>,
    rev: Option<String>,
    path: Option<String>,
    crate_name: Option<String>,
    version: Option<String>,
    source_url: String,
    manifest_url: Option<String>,
    readme_url: Option<String>,
}

#[derive(Debug, Clone, Serialize)]
struct ResolvedCatalogEntry {
    catalog_name: String,
    package_name: String,
    description: String,
    keywords: Vec<String>,
    categories: Vec<String>,
    repository: Option<String>,
    homepage: Option<String>,
    license: Option<String>,
    copper: Option<CopperMetadataResolved>,
    visual_url: Option<String>,
    visual_attribution: Option<VisualAttribution>,
    metadata_warnings: Vec<String>,
    source: ResolvedCatalogSource,
}

#[derive(Debug)]
struct SourceMetadata {
    package_name: String,
    description: Option<String>,
    keywords: Vec<String>,
    categories: Vec<String>,
    repository: Option<String>,
    homepage: Option<String>,
    license: Option<String>,
    copper: CopperMetadataPartial,
    source: ResolvedCatalogSource,
}

#[derive(Debug, Deserialize)]
struct CratesIoResponse {
    #[serde(rename = "crate")]
    krate: CratesIoCrate,
    versions: Vec<CratesIoVersion>,
}

#[derive(Debug, Deserialize)]
struct CratesIoCrate {
    name: String,
    description: Option<String>,
    homepage: Option<String>,
    repository: Option<String>,
    keywords: Vec<String>,
    categories: Vec<String>,
    newest_version: String,
    max_stable_version: Option<String>,
}

#[derive(Debug, Deserialize)]
struct CratesIoVersion {
    num: String,
    license: Option<String>,
}

struct Resolver<'a> {
    defaults: &'a CatalogDefaults,
    local_root: Option<&'a Path>,
    client: Client,
}

const ASSET_EXTENSIONS: [&str; 5] = ["svg", "webp", "png", "jpg", "jpeg"];

fn main() -> Result<()> {
    let cli = Cli::parse();
    match cli.command {
        Commands::Generate(args) => generate(args),
    }
}

fn generate(args: GenerateArgs) -> Result<()> {
    let raw = fs::read_to_string(&args.index)
        .with_context(|| format!("failed to read index file {}", args.index.display()))?;
    let index: CatalogIndex = Options::default()
        .with_default_extension(Extensions::IMPLICIT_SOME)
        .from_str(&raw)
        .with_context(|| format!("failed to parse RON index {}", args.index.display()))?;
    if index.version != 1 {
        bail!("unsupported catalog index version {}", index.version);
    }
    validate_sorted_entries(&index.entries)
        .context("catalog index entries must be sorted alphabetically by name")?;

    let resolver = Resolver {
        defaults: &index.defaults,
        local_root: args.local_root.as_deref(),
        client: Client::builder()
            .user_agent("cu-catalog/0.1 (+https://github.com/copper-project/copper-rs)")
            .build()
            .context("failed to build HTTP client")?,
    };

    let mut entries = index
        .entries
        .iter()
        .map(|entry| resolve_entry(&resolver, entry))
        .collect::<Result<Vec<_>>>()?;

    entries.sort_by(|left, right| left.catalog_name.cmp(&right.catalog_name));

    fs::create_dir_all(&args.output_dir)
        .with_context(|| format!("failed to create output dir {}", args.output_dir.display()))?;

    let assets_root = args
        .index
        .parent()
        .map(|parent| parent.join("assets"))
        .unwrap_or_else(|| PathBuf::from("assets"));
    attach_visual_urls(&mut entries, &assets_root, &args.output_dir)?;

    let json_path = args.output_dir.join("catalog.json");
    let markdown_path = args.output_dir.join("catalog.md");
    let html_path = args.output_dir.join("index.html");

    fs::write(&json_path, serde_json::to_string_pretty(&entries)?)
        .with_context(|| format!("failed to write {}", json_path.display()))?;
    fs::write(&markdown_path, render_markdown(&entries))
        .with_context(|| format!("failed to write {}", markdown_path.display()))?;
    fs::write(&html_path, render_html(&entries)?)
        .with_context(|| format!("failed to write {}", html_path.display()))?;

    println!("wrote {}", json_path.display());
    println!("wrote {}", markdown_path.display());
    println!("wrote {}", html_path.display());

    Ok(())
}

fn validate_sorted_entries(entries: &[CatalogIndexEntry]) -> Result<()> {
    for pair in entries.windows(2) {
        let left = &pair[0];
        let right = &pair[1];
        if left.name > right.name {
            bail!(
                "entry {} is out of order; it must come after {}",
                left.name,
                right.name
            );
        }
    }

    Ok(())
}

fn resolve_entry(
    resolver: &Resolver<'_>,
    entry: &CatalogIndexEntry,
) -> Result<ResolvedCatalogEntry> {
    let source_metadata = match &entry.source {
        CatalogSource::GitHub { repo, rev, path } => resolve_git_source(
            resolver,
            GitHost::GitHub,
            repo.as_deref(),
            rev.as_deref(),
            path,
        )
        .with_context(|| format!("failed to resolve GitHub entry {}", entry.name))?,
        CatalogSource::GitLab { repo, rev, path } => {
            resolve_git_source(resolver, GitHost::GitLab, Some(repo), Some(rev), path)
                .with_context(|| format!("failed to resolve GitLab entry {}", entry.name))?
        }
        CatalogSource::CratesIo {
            crate_name,
            version,
        } => resolve_crates_io_source(resolver, crate_name, version.as_deref())
            .with_context(|| format!("failed to resolve crates.io entry {}", entry.name))?,
    };

    let description = entry
        .overrides
        .description
        .clone()
        .or(source_metadata.description)
        .unwrap_or_default();

    let keywords = normalize_string_vec(
        entry
            .overrides
            .keywords
            .clone()
            .unwrap_or(source_metadata.keywords),
    );
    let categories = normalize_string_vec(
        entry
            .overrides
            .categories
            .clone()
            .unwrap_or(source_metadata.categories),
    );

    let repository = entry
        .overrides
        .repository
        .clone()
        .or(source_metadata.repository);
    let homepage = entry
        .overrides
        .homepage
        .clone()
        .or(source_metadata.homepage);
    let license = entry.overrides.license.clone().or(source_metadata.license);

    let (copper, metadata_warnings) =
        resolve_catalog_copper(&source_metadata.copper, &entry.overrides)
            .with_context(|| format!("entry {} is missing Copper metadata", entry.name))?;

    Ok(ResolvedCatalogEntry {
        catalog_name: entry.name.clone(),
        package_name: source_metadata.package_name,
        description,
        keywords,
        categories,
        repository,
        homepage,
        license,
        copper,
        visual_url: None,
        visual_attribution: entry.visual_attribution.clone(),
        metadata_warnings,
        source: source_metadata.source,
    })
}

fn resolve_git_source(
    resolver: &Resolver<'_>,
    host: GitHost,
    repo: Option<&str>,
    rev: Option<&str>,
    path: &str,
) -> Result<SourceMetadata> {
    let repo = repo
        .map(ToOwned::to_owned)
        .or_else(|| match host {
            GitHost::GitHub => resolver.defaults.github_repo.clone(),
            GitHost::GitLab => None,
        })
        .ok_or_else(|| anyhow!("missing Git repository"))?;
    let rev = rev
        .map(ToOwned::to_owned)
        .or_else(|| match host {
            GitHost::GitHub => resolver.defaults.github_rev.clone(),
            GitHost::GitLab => None,
        })
        .ok_or_else(|| anyhow!("missing Git revision"))?;

    let local_manifest_path = resolver
        .local_root
        .map(|local_root| local_root.join(path).join("Cargo.toml"));
    // Only the default repo lives in the local checkout: an external repo's `path` resolved
    // against it would read an unrelated manifest (for a root-level crate, Copper's own).
    let use_local_checkout = matches!(host, GitHost::GitHub)
        && resolver.defaults.github_repo.as_deref() == Some(repo.as_str())
        && local_manifest_path
            .as_ref()
            .is_some_and(|manifest_path| manifest_path.is_file());

    let crate_manifest = if use_local_checkout {
        let manifest_path = local_manifest_path
            .as_ref()
            .expect("local manifest path exists when use_local_checkout is true");
        fs::read_to_string(manifest_path)
            .with_context(|| format!("failed to read local manifest {}", manifest_path.display()))?
    } else {
        fetch_text(
            &resolver.client,
            &git_raw_url(host, &repo, &rev, &format!("{path}/Cargo.toml")),
        )?
    };

    let root_manifest = if use_local_checkout {
        let local_root = resolver
            .local_root
            .expect("local root exists when use_local_checkout is true");
        fs::read_to_string(local_root.join("Cargo.toml")).with_context(|| {
            format!(
                "failed to read local workspace manifest {}",
                local_root.join("Cargo.toml").display()
            )
        })?
    } else {
        fetch_text(
            &resolver.client,
            &git_raw_url(host, &repo, &rev, "Cargo.toml"),
        )?
    };

    let manifest: Value = toml::from_str(&crate_manifest)
        .with_context(|| format!("failed to parse crate manifest for {repo}:{path}"))?;
    let workspace_manifest: Value = toml::from_str(&root_manifest)
        .with_context(|| format!("failed to parse workspace manifest for repo {repo}"))?;

    let package_name = resolve_package_string(&manifest, Some(&workspace_manifest), "name")
        .with_context(|| format!("crate manifest at {repo}:{path} is missing package.name"))?;
    let description = resolve_package_string(&manifest, Some(&workspace_manifest), "description");
    let keywords = resolve_package_array(&manifest, Some(&workspace_manifest), "keywords");
    let categories = resolve_package_array(&manifest, Some(&workspace_manifest), "categories");
    let repository = resolve_package_string(&manifest, Some(&workspace_manifest), "repository");
    let homepage = resolve_package_string(&manifest, Some(&workspace_manifest), "homepage");
    let license = resolve_package_string(&manifest, Some(&workspace_manifest), "license");
    let copper = resolve_copper_metadata(&manifest)?;

    let readme_path = resolve_package_string(&manifest, Some(&workspace_manifest), "readme");
    let readme_url = if let Some(readme_path) = readme_path {
        Some(git_blob_url(
            host,
            &repo,
            &rev,
            &format!("{path}/{readme_path}"),
        ))
    } else if use_local_checkout
        && resolver
            .local_root
            .is_some_and(|local_root| local_root.join(path).join("README.md").is_file())
    {
        Some(git_blob_url(
            host,
            &repo,
            &rev,
            &format!("{path}/README.md"),
        ))
    } else {
        None
    };

    Ok(SourceMetadata {
        package_name,
        description,
        keywords,
        categories,
        repository,
        homepage,
        license,
        copper,
        source: ResolvedCatalogSource {
            source_type: match host {
                GitHost::GitHub => "github",
                GitHost::GitLab => "gitlab",
            }
            .to_owned(),
            repo: Some(repo.clone()),
            rev: Some(rev.clone()),
            path: Some(path.to_owned()),
            crate_name: None,
            version: Some(rev.clone()),
            source_url: git_tree_url(host, &repo, &rev, path),
            manifest_url: Some(git_blob_url(
                host,
                &repo,
                &rev,
                &format!("{path}/Cargo.toml"),
            )),
            readme_url,
        },
    })
}

fn resolve_crates_io_source(
    resolver: &Resolver<'_>,
    crate_name: &str,
    requested_version: Option<&str>,
) -> Result<SourceMetadata> {
    let url = format!("https://crates.io/api/v1/crates/{crate_name}");
    let response = resolver
        .client
        .get(&url)
        .send()
        .with_context(|| format!("failed to fetch crates.io metadata for {crate_name}"))?
        .error_for_status()
        .with_context(|| format!("crates.io returned an error for {crate_name}"))?
        .json::<CratesIoResponse>()
        .with_context(|| format!("failed to decode crates.io response for {crate_name}"))?;

    let version = requested_version
        .map(ToOwned::to_owned)
        .or_else(|| response.krate.max_stable_version.clone())
        .unwrap_or_else(|| response.krate.newest_version.clone());

    let license = response
        .versions
        .iter()
        .find(|candidate| candidate.num == version)
        .and_then(|candidate| candidate.license.clone());

    Ok(SourceMetadata {
        package_name: response.krate.name.clone(),
        description: response.krate.description.clone(),
        keywords: response.krate.keywords.clone(),
        categories: response.krate.categories.clone(),
        repository: response.krate.repository.clone(),
        homepage: response.krate.homepage.clone(),
        license,
        copper: CopperMetadataPartial::default(),
        source: ResolvedCatalogSource {
            source_type: "crates.io".to_owned(),
            repo: None,
            rev: None,
            path: None,
            crate_name: Some(response.krate.name.clone()),
            version: Some(version.clone()),
            source_url: format!("https://crates.io/crates/{}", response.krate.name),
            manifest_url: None,
            readme_url: None,
        },
    })
}

fn fetch_text(client: &Client, url: &str) -> Result<String> {
    client
        .get(url)
        .send()
        .with_context(|| format!("failed to fetch {url}"))?
        .error_for_status()
        .with_context(|| format!("request returned an error for {url}"))?
        .text()
        .with_context(|| format!("failed to read response body from {url}"))
}

fn resolve_package_string(
    manifest: &Value,
    workspace_manifest: Option<&Value>,
    key: &str,
) -> Option<String> {
    let package = manifest.get("package")?.as_table()?;
    match package.get(key) {
        Some(Value::String(value)) => Some(value.clone()),
        Some(Value::Table(table))
            if table.get("workspace").and_then(Value::as_bool) == Some(true) =>
        {
            resolve_workspace_string(workspace_manifest, key)
        }
        _ => None,
    }
}

fn resolve_package_array(
    manifest: &Value,
    workspace_manifest: Option<&Value>,
    key: &str,
) -> Vec<String> {
    let Some(package) = manifest.get("package").and_then(Value::as_table) else {
        return Vec::new();
    };
    match package.get(key) {
        Some(Value::Array(values)) => values
            .iter()
            .filter_map(Value::as_str)
            .map(ToOwned::to_owned)
            .collect(),
        Some(Value::Table(table))
            if table.get("workspace").and_then(Value::as_bool) == Some(true) =>
        {
            resolve_workspace_array(workspace_manifest, key)
        }
        _ => Vec::new(),
    }
}

fn resolve_workspace_string(workspace_manifest: Option<&Value>, key: &str) -> Option<String> {
    workspace_manifest?
        .get("workspace")?
        .get("package")?
        .get(key)?
        .as_str()
        .map(ToOwned::to_owned)
}

fn resolve_workspace_array(workspace_manifest: Option<&Value>, key: &str) -> Vec<String> {
    workspace_manifest
        .and_then(|manifest| manifest.get("workspace"))
        .and_then(|workspace| workspace.get("package"))
        .and_then(|package| package.get(key))
        .and_then(Value::as_array)
        .map(|values| {
            values
                .iter()
                .filter_map(Value::as_str)
                .map(ToOwned::to_owned)
                .collect()
        })
        .unwrap_or_default()
}

fn resolve_copper_metadata(manifest: &Value) -> Result<CopperMetadataPartial> {
    let Some(package) = manifest.get("package") else {
        return Ok(CopperMetadataPartial::default());
    };
    let Some(metadata) = package.get("metadata") else {
        return Ok(CopperMetadataPartial::default());
    };
    let Some(copper) = metadata.get("copper") else {
        return Ok(CopperMetadataPartial::default());
    };

    copper
        .clone()
        .try_into()
        .context("failed to decode [package.metadata.copper]")
}

fn merge_copper_metadata(
    source: &CopperMetadataPartial,
    overrides: &CatalogOverrides,
) -> Result<CopperMetadataResolved> {
    let kind = overrides
        .kind
        .clone()
        .or_else(|| source.kind.clone())
        .context("missing kind")?;
    let domains = normalize_string_vec(
        overrides
            .domains
            .clone()
            .or_else(|| source.domains.clone())
            .unwrap_or_default(),
    );
    if domains.is_empty() {
        bail!("missing domains");
    }

    let environments = normalize_string_vec(
        overrides
            .environments
            .clone()
            .or_else(|| source.environments.clone())
            .unwrap_or_default(),
    );
    if environments.is_empty() {
        bail!("missing environments");
    }

    let environment_set: BTreeSet<_> = environments.iter().cloned().collect();
    let host_os = normalize_string_vec(
        overrides
            .host_os
            .clone()
            .or_else(|| source.host_os.clone())
            .unwrap_or_default(),
    );
    let embedded_targets = normalize_string_vec(
        overrides
            .embedded_targets
            .clone()
            .or_else(|| source.embedded_targets.clone())
            .unwrap_or_default(),
    );

    if !host_os.is_empty() && !environment_set.contains("host") {
        bail!("host_os requires the host environment");
    }
    if !embedded_targets.is_empty() && !environment_set.contains("embedded") {
        bail!("embedded_targets requires the embedded environment");
    }

    Ok(CopperMetadataResolved {
        kind,
        domains,
        environments,
        host_os,
        embedded_targets,
    })
}

fn resolve_catalog_copper(
    source: &CopperMetadataPartial,
    overrides: &CatalogOverrides,
) -> Result<(Option<CopperMetadataResolved>, Vec<String>)> {
    match merge_copper_metadata(source, overrides) {
        Ok(copper) => Ok((Some(copper), Vec::new())),
        Err(_err) if overrides.allow_missing_copper_metadata => Ok((
            None,
            vec![summarize_copper_metadata_issue(source, overrides)],
        )),
        Err(err) => Err(err),
    }
}

fn summarize_copper_metadata_issue(
    source: &CopperMetadataPartial,
    overrides: &CatalogOverrides,
) -> String {
    let mut missing = Vec::new();

    if overrides.kind.as_ref().or(source.kind.as_ref()).is_none() {
        missing.push("kind");
    }

    let domains = normalize_string_vec(
        overrides
            .domains
            .clone()
            .or_else(|| source.domains.clone())
            .unwrap_or_default(),
    );
    if domains.is_empty() {
        missing.push("domains");
    }

    let environments = normalize_string_vec(
        overrides
            .environments
            .clone()
            .or_else(|| source.environments.clone())
            .unwrap_or_default(),
    );
    if environments.is_empty() {
        missing.push("environments");
    }

    if missing.is_empty() {
        "Copper metadata incomplete".to_owned()
    } else {
        format!("Copper metadata missing: {}", missing.join(", "))
    }
}

fn normalize_string_vec(values: Vec<String>) -> Vec<String> {
    values
        .into_iter()
        .map(|value| value.trim().to_owned())
        .filter(|value| !value.is_empty())
        .collect::<BTreeSet<_>>()
        .into_iter()
        .collect()
}

fn attach_visual_urls(
    entries: &mut [ResolvedCatalogEntry],
    assets_root: &Path,
    output_dir: &Path,
) -> Result<()> {
    let output_dir = fs::canonicalize(output_dir)
        .with_context(|| format!("failed to canonicalize output dir {}", output_dir.display()))?;
    let components_dir = assets_root.join("components");
    let domains_dir = assets_root.join("domains");

    for entry in entries {
        entry.visual_url = resolve_visual_url(entry, &components_dir, &domains_dir, &output_dir)?;
    }

    Ok(())
}

fn resolve_visual_url(
    entry: &ResolvedCatalogEntry,
    components_dir: &Path,
    domains_dir: &Path,
    output_dir: &Path,
) -> Result<Option<String>> {
    let Some(asset_path) = find_visual_asset(entry, components_dir, domains_dir) else {
        return Ok(None);
    };

    let asset_path = fs::canonicalize(&asset_path)
        .with_context(|| format!("failed to canonicalize asset {}", asset_path.display()))?;
    let relative = relative_path(output_dir, &asset_path);

    Ok(Some(relative.to_string_lossy().replace('\\', "/")))
}

fn find_visual_asset(
    entry: &ResolvedCatalogEntry,
    components_dir: &Path,
    domains_dir: &Path,
) -> Option<PathBuf> {
    find_asset_by_stem(components_dir, &entry.catalog_name).or_else(|| {
        entry.copper.as_ref().and_then(|copper| {
            copper.domains.iter().find_map(|domain| {
                let stem = domain.replace('/', "-");
                find_asset_by_stem(domains_dir, &stem)
            })
        })
    })
}

fn find_asset_by_stem(dir: &Path, stem: &str) -> Option<PathBuf> {
    ASSET_EXTENSIONS
        .iter()
        .map(|extension| dir.join(format!("{stem}.{extension}")))
        .find(|candidate| candidate.is_file())
}

fn relative_path(from_dir: &Path, to_path: &Path) -> PathBuf {
    let from_components: Vec<_> = from_dir.components().collect();
    let to_components: Vec<_> = to_path.components().collect();
    let common_len = from_components
        .iter()
        .zip(to_components.iter())
        .take_while(|(left, right)| left == right)
        .count();

    let mut relative = PathBuf::new();
    for _ in common_len..from_components.len() {
        relative.push("..");
    }
    for component in &to_components[common_len..] {
        relative.push(component.as_os_str());
    }

    relative
}

fn render_markdown(entries: &[ResolvedCatalogEntry]) -> String {
    let mut counts: BTreeMap<&str, usize> = BTreeMap::new();
    for entry in entries {
        let kind = entry
            .copper
            .as_ref()
            .map(|copper| copper.kind.as_str())
            .unwrap_or("unclassified");
        *counts.entry(kind).or_default() += 1;
    }

    let mut out = String::new();
    out.push_str("# Copper Catalog\n\n");
    out.push_str("Generated from `catalog/index.ron` plus Cargo package metadata.\n\n");
    out.push_str("## Counts\n\n");
    for (kind, count) in counts {
        out.push_str(&format!("- `{kind}`: {count}\n"));
    }
    out.push_str("\n## Entries\n\n");
    out.push_str("| Crate | Kind | Domains | Environments | Description |\n");
    out.push_str("| --- | --- | --- | --- | --- |\n");

    for entry in entries {
        let crate_link = markdown_link(&entry.package_name, &entry.source.source_url);
        let kind = entry
            .copper
            .as_ref()
            .map(|copper| copper.kind.as_str())
            .unwrap_or("unclassified");
        let domains = entry
            .copper
            .as_ref()
            .map(|copper| copper.domains.join(", "))
            .unwrap_or_else(|| entry.metadata_warnings.join("; "));
        let environments = entry
            .copper
            .as_ref()
            .map(render_environment_summary)
            .unwrap_or_else(|| "metadata needed".to_owned());
        let description = escape_markdown_cell(&entry.description);
        out.push_str(&format!(
            "| {crate_link} | `{}` | {} | {} | {} |\n",
            kind,
            escape_markdown_cell(&domains),
            escape_markdown_cell(&environments),
            description,
        ));
    }

    out
}

fn render_html(entries: &[ResolvedCatalogEntry]) -> Result<String> {
    let data =
        serde_json::to_string(entries).context("failed to serialize catalog JSON for HTML")?;
    Ok(HTML_TEMPLATE.replace("__CATALOG_DATA__", &data.replace('<', "\\u003c")))
}

fn render_environment_summary(copper: &CopperMetadataResolved) -> String {
    let mut pieces = Vec::new();
    pieces.push(copper.environments.join(", "));
    if !copper.host_os.is_empty() {
        pieces.push(format!("host_os: {}", copper.host_os.join(", ")));
    }
    if !copper.embedded_targets.is_empty() {
        pieces.push(format!(
            "embedded_targets: {}",
            copper.embedded_targets.join(", ")
        ));
    }
    pieces.join(" | ")
}

fn markdown_link(label: &str, url: &str) -> String {
    format!(
        "[`{}`]({})",
        escape_markdown_cell(label),
        escape_markdown_cell(url)
    )
}

fn escape_markdown_cell(value: &str) -> String {
    value.replace('|', "\\|").replace('\n', " ")
}

fn git_raw_url(host: GitHost, repo: &str, rev: &str, path: &str) -> String {
    match host {
        GitHost::GitHub => format!("https://raw.githubusercontent.com/{repo}/{rev}/{path}"),
        GitHost::GitLab => format!("https://gitlab.com/{repo}/-/raw/{rev}/{path}"),
    }
}

fn git_tree_url(host: GitHost, repo: &str, rev: &str, path: &str) -> String {
    match host {
        GitHost::GitHub => format!("https://github.com/{repo}/tree/{rev}/{path}"),
        GitHost::GitLab => format!("https://gitlab.com/{repo}/-/tree/{rev}/{path}"),
    }
}

fn git_blob_url(host: GitHost, repo: &str, rev: &str, path: &str) -> String {
    match host {
        GitHost::GitHub => format!("https://github.com/{repo}/blob/{rev}/{path}"),
        GitHost::GitLab => format!("https://gitlab.com/{repo}/-/blob/{rev}/{path}"),
    }
}

const HTML_TEMPLATE: &str = include_str!("catalog.html");
