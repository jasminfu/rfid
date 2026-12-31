function generateSidebar() {
  const activePage = document.querySelector('.page');
  const sidebar = document.getElementById('sidebar');
  
  // The home page has no sidebar
  if (!activePage || !sidebar) return;
  
  const headers = activePage.querySelectorAll('h1, h2, h3');
  
  if (headers.length === 0) {
    sidebar.innerHTML = '<p>No headings found</p>';
    return;
  }
  
  let sidebarHTML = `
    <a href="../../" class="sidebar-back">All projects</a>
    <ul class="sidebar-nav">
  `;
  
  let currentH1 = null;
  let h1Index = 0;
  
  headers.forEach(header => {
    if (!header.id) {
      header.id = `header-${Math.random().toString(36).substr(2, 9)}`;
    }
    
    if (header.tagName === 'H1') {
      // Close previous H1 section if exists
      if (currentH1 !== null) {
        sidebarHTML += `</ul></li>`;
      }
      
      // Start new H1 section
      sidebarHTML += `
        <li class="sidebar-h1-item">
          <div class="sidebar-h1-toggle" data-h1-index="${h1Index}">
            <span class="toggle-icon">▶</span>
            <a href="#${header.id}" class="sidebar-link sidebar-link-h1" data-target="${header.id}">
              ${header.textContent}
            </a>
          </div>
          <ul class="sidebar-submenu" data-h1-submenu="${h1Index}" style="display: none;">
      `;
      
      currentH1 = header.textContent;
      h1Index++;
    } 
    else if (header.tagName === 'H2' || header.tagName === 'H3') {
      // Add H2 or H3 to current submenu
      let indent = header.tagName === 'H2' ? 20 : 40;
      let size = header.tagName === 'H2' ? 12 : 10;
      
      sidebarHTML += `
        <li style="margin-left: ${indent}px;">
          <a href="#${header.id}" class="sidebar-link sidebar-link-sub" data-target="${header.id}" style="font-size: ${size}px;">
            ${header.textContent}
          </a>
        </li>
      `;
    }
  });
  
  // Close the last H1 section
  if (currentH1 !== null) {
    sidebarHTML += `</ul></li>`;
  }
  
  sidebarHTML += '</ul>';
  sidebar.innerHTML = sidebarHTML;
  
  // Add toggle functionality
  document.querySelectorAll('.sidebar-h1-toggle').forEach(toggle => {
    toggle.addEventListener('click', function(e) {
      // Don't trigger if clicking on the actual link
      if (e.target.tagName === 'A') return;
      
      const h1Index = this.getAttribute('data-h1-index');
      const submenu = document.querySelector(`.sidebar-submenu[data-h1-submenu="${h1Index}"]`);
      const icon = this.querySelector('.toggle-icon');
      
      if (submenu.style.display === 'none') {
        submenu.style.display = 'block';
        icon.textContent = '▼';
      } else {
        submenu.style.display = 'none';
        icon.textContent = '▶';
      }
    });
  });
}

// Home page: show only the cards that have the chosen tag.
// The tag is kept in the address (?tag=feeder) so a filtered list can be linked to.
function setupFilters() {
  const filters = document.getElementById('filters');
  if (!filters) return;

  const buttons = [...filters.querySelectorAll('button')];
  const cards = document.querySelectorAll('.card');

  function applyFilter() {
    const wanted = new URLSearchParams(location.search).get('tag') || '';
    const tag = buttons.some(b => b.dataset.filter === wanted) ? wanted : '';
    buttons.forEach(b => b.setAttribute('aria-pressed', String(b.dataset.filter === tag)));
    cards.forEach(card => {
      card.hidden = tag !== '' && !card.dataset.tags.split(' ').includes(tag);
    });
  }

  buttons.forEach(button => {
    button.addEventListener('click', () => {
      const tag = button.dataset.filter;
      history.replaceState(null, '', tag ? `?tag=${tag}` : location.pathname);
      applyFilter();
    });
  });

  filters.hidden = false;
  applyFilter();
}

generateSidebar();
setupFilters();
